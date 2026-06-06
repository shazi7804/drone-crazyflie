#!/usr/bin/env python3
"""Crazyflie 2.1+ 飛前健康檢查 — 用 rich 表格一次列出所有狀態。

改進重點：
- 讀韌體 supervisor（canFly / canBeArmed / isTumbled …），用韌體自己的判斷而非自行猜測
- Kalman 估計器收斂度檢查（裝 Flow deck 時起飛前必看）
- 每項數值多筆取樣，避免單筆抖動誤判
- 連線逾時與友善錯誤處理，不會直接崩潰
"""
import datetime
import glob
import html
import json
import os
import statistics
import sys

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncLogger import SyncLogger
from cflib.utils import uri_helper
from rich.console import Console
from rich.panel import Panel
from rich.table import Table
from rich import box

import device_info

URI = uri_helper.uri_from_env(default='radio://0/80/2M')
console = Console()

# 判定等級
OK, WARN, FAIL, NA = 'ok', 'warn', 'fail', 'na'
ICON = {OK: '✅', WARN: '🟡', FAIL: '❌', NA: '—'}
STYLE = {OK: 'green', WARN: 'yellow', FAIL: 'bold red', NA: 'dim'}

# supervisor.info 的 bit 定義（cfclient / 韌體一致）
SUP_BITS = {
    'canBeArmed': 0,
    'isArmed': 1,
    'autoArm': 2,
    'canFly': 3,
    'isFlying': 4,
    'isTumbled': 5,
    'isLocked': 6,
}


def sample(scf, name, period, variables, n=5):
    """讀 n 筆 log，回傳 {var: [值, ...]}。讀不到回傳空 dict。"""
    lg = LogConfig(name=name, period_in_ms=period)
    for var, typ in variables:
        lg.add_variable(var, typ)
    out = {var: [] for var, _ in variables}
    with SyncLogger(scf, lg) as logger:
        for entry in logger:
            for var in out:
                out[var].append(entry[1].get(var))
            if all(len(v) >= n for v in out.values()):
                break
    return out


def avg(values):
    vals = [v for v in values if v is not None]
    return statistics.fmean(vals) if vals else None


def has_param(cf, param):
    try:
        cf.param.get_value(param)
        return True
    except Exception:
        return False


def check_decks(cf, rows):
    decks = {
        'Flow deck v2': 'deck.bcFlow2',
        'Multi-ranger': 'deck.bcMultiranger',
        'Z-ranger': 'deck.bcZRanger2',
    }
    flow_installed = False
    for label, param in decks.items():
        try:
            v = cf.param.get_value(param)
            installed = (v == '1')
            if label.startswith('Flow') and installed:
                flow_installed = True
            rows.append((label, OK if installed else NA,
                         '已安裝' if installed else '無'))
        except Exception:
            rows.append((label, NA, '參數不存在'))
    return flow_installed


def check_battery(scf, rows):
    data = sample(scf, 'bat', 200, [
        ('pm.vbat', 'float'),
        ('pm.state', 'uint8_t'),
    ])
    vbat = avg(data['pm.vbat'])
    pstate_vals = [v for v in data['pm.state'] if v is not None]
    pstate = pstate_vals[-1] if pstate_vals else -1
    states = {0: '放電中', 1: '充電中', 2: '已充飽', 3: '低電量', 4: '關機中'}

    if vbat is None:
        rows.append(('電池電壓', FAIL, '讀不到'))
        return False, None
    if vbat >= 4.0:
        lvl, note = OK, f'{vbat:.2f} V 充足'
    elif vbat >= 3.8:
        lvl, note = OK, f'{vbat:.2f} V 中等'
    elif vbat >= 3.7:
        lvl, note = WARN, f'{vbat:.2f} V 偏低，建議充電'
    else:
        lvl, note = FAIL, f'{vbat:.2f} V 過低，韌體會拒飛'
    # 韌體已回報低電量直接降級
    if pstate == 3:
        lvl = FAIL
    rows.append(('電池電壓', lvl, note))
    rows.append(('電源狀態', WARN if pstate == 3 else NA,
                 states.get(pstate, str(pstate))))
    return lvl != FAIL, vbat


def check_attitude(scf, rows):
    data = sample(scf, 'state', 100, [
        ('stabilizer.roll', 'float'),
        ('stabilizer.pitch', 'float'),
        ('stabilizer.yaw', 'float'),
        ('stateEstimate.z', 'float'),
    ])
    roll = avg(data['stabilizer.roll'])
    pitch = avg(data['stabilizer.pitch'])
    yaw = avg(data['stabilizer.yaw'])
    z = avg(data['stateEstimate.z'])
    if roll is None or pitch is None:
        rows.append(('水平度', FAIL, '讀不到姿態'))
        return False
    detail = f'R{roll:+.1f} P{pitch:+.1f} Y{yaw:+.0f}°'
    level = abs(roll) < 5 and abs(pitch) < 5
    rows.append(('水平度', OK if level else FAIL,
                 detail if level else detail + ' 沒放平！'))
    rows.append(('估計高度 z', NA, f'{z:.3f} m' if z is not None else '—'))
    return level


def check_kalman(scf, rows, flow_installed):
    """Kalman 收斂度：var 太大代表估計還在飄，不該起飛。"""
    if not flow_installed:
        rows.append(('Kalman 收斂', NA, '無 Flow deck，略過'))
        return True
    data = sample(scf, 'kalmanVar', 100, [
        ('kalman.varPX', 'float'),
        ('kalman.varPY', 'float'),
        ('kalman.varPZ', 'float'),
    ])
    vx, vy, vz = (avg(data['kalman.varPX']), avg(data['kalman.varPY']),
                  avg(data['kalman.varPZ']))
    if None in (vx, vy, vz):
        rows.append(('Kalman 收斂', NA, '讀不到 var'))
        return True
    worst = max(vx, vy, vz)
    detail = f'maxVar={worst:.4f}'
    # 經驗閾值：< 0.001 視為收斂良好，< 0.01 尚可，更大代表還在飄
    if worst < 0.001:
        rows.append(('Kalman 收斂', OK, detail + ' 已收斂'))
        return True
    elif worst < 0.01:
        rows.append(('Kalman 收斂', WARN, detail + ' 將收斂，再等幾秒'))
        return True
    else:
        rows.append(('Kalman 收斂', FAIL, detail + ' 未收斂，會亂衝'))
        return False


def check_range(scf, rows, flow_installed):
    if not flow_installed:
        rows.append(('ToF 離地讀數', NA, '無 Flow deck，略過'))
        return
    try:
        data = sample(scf, 'range', 100, [('range.zrange', 'uint16_t')])
        zr = avg(data['range.zrange'])
        if zr and zr > 0:
            rows.append(('ToF 離地讀數', OK, f'{zr:.0f} mm'))
        else:
            rows.append(('ToF 離地讀數', WARN, '無讀數'))
    except Exception:
        rows.append(('ToF 離地讀數', NA, '無法讀 range'))


def check_supervisor(scf, rows):
    """讀韌體 supervisor.info —— 韌體自己的能不能飛判斷，最權威。"""
    cf = scf.cf
    if not _toc_has(cf, 'supervisor', 'info'):
        rows.append(('supervisor', NA, '韌體無此 log（版本較舊）'))
        return None  # None = 未知，不納入硬性阻擋
    data = sample(scf, 'sup', 100, [('supervisor.info', 'uint16_t')], n=3)
    vals = [v for v in data['supervisor.info'] if v is not None]
    if not vals:
        rows.append(('supervisor', NA, '讀不到'))
        return None
    info = vals[-1]
    flags = {name: bool(info >> bit & 1) for name, bit in SUP_BITS.items()}
    can_fly = flags['canFly']
    tumbled = flags['isTumbled']
    locked = flags['isLocked']

    # 飛前該看的是 canBeArmed（能不能 arm）；canFly 要 arm 且就緒後才會變 1，
    # 飛前本來就是 0，不能拿來當阻擋條件。
    can_be_armed = flags['canBeArmed']
    notes = [f"canBeArmed={int(can_be_armed)}"]
    if flags['isArmed']:
        notes.append('已 armed')
    if tumbled:
        notes.append('isTumbled!')
    if locked:
        notes.append('isLocked!')

    if tumbled or locked:
        lvl = FAIL  # 翻倒 / 鎖定 = 硬阻擋
    elif not can_be_armed:
        lvl = WARN  # 通常是電量不足，充電後即可
    else:
        lvl = OK
    rows.append(('supervisor', lvl, ' '.join(notes)))
    return lvl != FAIL


def _toc_has(cf, group, name):
    """檢查 log TOC 是否有某個變數，避免在舊韌體上炸掉。"""
    try:
        return cf.log.toc.get_element(group, name) is not None
    except Exception:
        return False


# 針對各項目給的具體排除建議（出現 WARN/FAIL 時顯示在報告裡）
ADVICE = {
    '電池電壓': '關機後接 USB 充電 1～1.5 小時（關機充最快）；充飽 LED 會熄。電壓需 ≥4.0V 才穩。',
    '電源狀態': '若顯示「放電中」卻插著 USB，代表開機+deck 的耗電抵銷了充電；請關機再充。',
    'supervisor': 'canBeArmed=0 多半是電量不足，充飽後會變 1。若是 isTumbled/isLocked，請把機體放平、重新上電。',
    'ToF 離地讀數': 'Flow deck 朝下的 ToF；把機體放在地面、離地約 5～30cm，鏡頭別被遮住，再測一次。',
    'Kalman 收斂': '放在平整不反光的表面靜置數秒讓估計器收斂；varPZ 仍大就重新上電。',
    '水平度': '機體沒放平，supervisor 會判定 tumbled 拒飛；放到水平桌面再測。',
}


def verdict(rows):
    """從各列等級彙總出 (level, title, items)。level ∈ {OK,WARN,FAIL}"""
    fails = [label for label, lvl, _ in rows if lvl == FAIL]
    warns = [label for label, lvl, _ in rows if lvl == WARN]
    if fails:
        return FAIL, '禁止起飛', fails
    if warns:
        return WARN, '可起飛但有注意事項', warns
    return OK, 'READY TO FLY', []


def render_device(info):
    """在 console 印一張設備資訊卡。"""
    if not info:
        return
    proto = info.get('protocol_version')
    lines = [
        f"[bold cyan]URI[/]          {info.get('uri', '?')}",
        f"[bold cyan]韌體版本[/]     {info.get('firmware') or '未知'}",
        f"[bold cyan]Protocol[/]     {'v' + str(proto) if proto is not None else '未知'}",
        f"[bold cyan]CPU 唯一 ID[/]  {info.get('cpu_id') or '未知'}",
        f"[bold cyan]擴充板[/]       {'、'.join(info.get('decks', [])) or '無'}",
        f"[bold cyan]Param/Log[/]    {info.get('n_params')} params · {info.get('n_logs')} logs"
        f"  [dim](cflib {info.get('cflib') or '?'})[/]",
    ]
    console.print(Panel('\n'.join(lines), title='🛰️  設備資訊',
                        border_style='cyan', box=box.ROUNDED))


def render(rows):
    table = Table(box=box.ROUNDED, show_header=True, header_style='bold cyan',
                  title='🚁 Crazyflie 2.1+ 飛前健康檢查', title_style='bold')
    table.add_column('項目', style='bold', width=16)
    table.add_column('狀態', justify='center', width=4)
    table.add_column('數值 / 說明')
    for label, lvl, detail in rows:
        table.add_row(label, ICON[lvl], f'[{STYLE[lvl]}]{detail}[/]')
    console.print(table)

    lvl, title, items = verdict(rows)
    if lvl == FAIL:
        body = '🔴  ' + title + ' — 以下項目必須先解決：\n   ❌ ' + '、'.join(items)
        console.print(Panel(body, style='bold red', box=box.HEAVY))
    elif lvl == WARN:
        body = ('🟡  ' + title + '：\n   🟡 ' + '、'.join(items) +
                '\n（多半是電量偏低 / canBeArmed=0，充電後通常轉綠）')
        console.print(Panel(body, style='bold yellow', box=box.HEAVY))
    else:
        console.print(Panel('🟢  ' + title + '\n記得程式裡要 send_arming_request(True)',
                            style='bold green', box=box.HEAVY))


HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Crazyflie 飛前檢查報告 · {timestamp}</title>
<style>
  :root {{
    --ok:#16a34a; --warn:#d97706; --fail:#dc2626; --na:#94a3b8;
    --bg:#0f172a; --card:#1e293b; --line:#334155; --text:#e2e8f0; --muted:#94a3b8;
  }}
  * {{ box-sizing:border-box; }}
  body {{
    margin:0; padding:40px 16px; background:var(--bg); color:var(--text);
    font-family:-apple-system,"PingFang TC","Microsoft JhengHei",Segoe UI,sans-serif;
    line-height:1.6;
  }}
  .wrap {{ max-width:860px; margin:0 auto; }}
  header {{ text-align:center; margin-bottom:28px; }}
  header h1 {{ margin:0 0 6px; font-size:28px; }}
  header .meta {{ color:var(--muted); font-size:14px; }}

  /* 炫砲設備面板 */
  .hero {{
    position:relative; overflow:hidden; border-radius:20px; margin:0 0 24px;
    padding:32px; border:1px solid var(--line);
    background:
      radial-gradient(1200px 200px at 10% -20%, rgba(56,189,248,.22), transparent 60%),
      radial-gradient(900px 220px at 110% 0%, rgba(168,85,247,.20), transparent 55%),
      linear-gradient(180deg,#13203a 0%, #0c1428 100%);
  }}
  .hero::after {{
    content:""; position:absolute; inset:0; pointer-events:none;
    background:repeating-linear-gradient(0deg,rgba(255,255,255,.025) 0 1px,transparent 1px 3px);
    mix-blend-mode:overlay;
  }}
  .hero-top {{ display:flex; align-items:center; gap:20px; position:relative; z-index:1; }}
  .hero-emoji {{ font-size:60px; filter:drop-shadow(0 0 14px rgba(56,189,248,.6)); }}
  .hero-id h2 {{ margin:0; font-size:26px; letter-spacing:.5px; }}
  .hero-id .sub {{ color:#7dd3fc; font-family:ui-monospace,Menlo,monospace; font-size:13px; }}
  .pill {{ display:inline-block; padding:3px 12px; border-radius:999px; font-size:12px;
           font-weight:700; background:rgba(56,189,248,.16); color:#7dd3fc;
           border:1px solid rgba(56,189,248,.35); margin:6px 6px 0 0; }}
  .pill.deck {{ background:rgba(168,85,247,.16); color:#d8b4fe; border-color:rgba(168,85,247,.4); }}
  .specs {{ position:relative; z-index:1; margin-top:24px; display:grid;
            grid-template-columns:repeat(auto-fit,minmax(180px,1fr)); gap:12px; }}
  .spec {{ background:rgba(2,6,23,.45); border:1px solid var(--line);
           border-radius:12px; padding:12px 14px; }}
  .spec .k {{ color:var(--muted); font-size:11px; text-transform:uppercase; letter-spacing:.08em; }}
  .spec .v {{ font-family:ui-monospace,Menlo,monospace; font-size:15px; margin-top:3px;
              word-break:break-all; }}

  .verdict {{
    border-radius:16px; padding:24px 28px; margin:0 0 28px;
    display:flex; align-items:center; gap:20px; border:1px solid var(--line);
  }}
  .verdict .dot {{ font-size:44px; line-height:1; }}
  .verdict h2 {{ margin:0 0 4px; font-size:24px; }}
  .verdict p {{ margin:0; color:var(--muted); }}
  .verdict.ok   {{ background:rgba(22,163,74,.12);  border-color:var(--ok); }}
  .verdict.warn {{ background:rgba(217,119,6,.12);  border-color:var(--warn); }}
  .verdict.fail {{ background:rgba(220,38,38,.12);  border-color:var(--fail); }}
  table {{ width:100%; border-collapse:collapse; background:var(--card);
           border-radius:14px; overflow:hidden; border:1px solid var(--line); }}
  th,td {{ padding:14px 18px; text-align:left; border-bottom:1px solid var(--line); }}
  th {{ background:#0b1220; color:var(--muted); font-weight:600; font-size:13px;
        letter-spacing:.05em; text-transform:uppercase; }}
  tr:last-child td {{ border-bottom:none; }}
  .item {{ font-weight:600; white-space:nowrap; }}
  .badge {{ display:inline-block; padding:3px 12px; border-radius:999px;
            font-size:13px; font-weight:700; }}
  .badge.ok   {{ background:rgba(22,163,74,.2);  color:#4ade80; }}
  .badge.warn {{ background:rgba(217,119,6,.2);  color:#fbbf24; }}
  .badge.fail {{ background:rgba(220,38,38,.2);  color:#f87171; }}
  .badge.na   {{ background:rgba(148,163,184,.15); color:var(--na); }}
  .detail {{ color:var(--text); }}
  .advice {{ margin-top:28px; }}
  .advice h3 {{ font-size:16px; margin:0 0 12px; }}
  .advice ul {{ list-style:none; padding:0; margin:0; }}
  .advice li {{ background:var(--card); border:1px solid var(--line);
                border-left:4px solid var(--warn); border-radius:10px;
                padding:12px 16px; margin-bottom:10px; }}
  .advice li b {{ color:#fbbf24; }}
  footer {{ text-align:center; color:var(--muted); font-size:12px; margin-top:32px; }}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <h1>🚁 Crazyflie 2.1+ 飛前健康檢查</h1>
    <div class="meta">URI {uri} · 產生時間 {timestamp}</div>
  </header>

  {hero_block}

  <div class="verdict {v_cls}">
    <div class="dot">{v_dot}</div>
    <div>
      <h2>{v_title}</h2>
      <p>{v_sub}</p>
    </div>
  </div>

  <table>
    <thead><tr><th>項目</th><th>狀態</th><th>數值 / 說明</th></tr></thead>
    <tbody>
      {table_rows}
    </tbody>
  </table>

  {advice_block}

  <footer>由 preflight_health_check.py 自動產生</footer>
</div>
</body>
</html>
"""


def _hero_html(info):
    """把設備資訊組成炫砲 hero 區塊。info 為 device_info.collect() 的 dict（可為 None）。"""
    if not info:
        return ''

    def spec(k, v):
        return ('<div class="spec"><div class="k">{k}</div>'
                '<div class="v">{v}</div></div>').format(
                    k=html.escape(k), v=html.escape(str(v)) if v else '—')

    proto = info.get('protocol_version')
    specs = ''.join([
        spec('韌體版本', info.get('firmware') or '未知'),
        spec('CRTP Protocol', f'v{proto}' if proto is not None else '未知'),
        spec('CPU 唯一 ID', info.get('cpu_id') or '未知'),
        spec('cflib', info.get('cflib') or '—'),
        spec('Param 數量', info.get('n_params')),
        spec('Log 變數數量', info.get('n_logs')),
    ])

    pills = ''.join(
        f'<span class="pill deck">🧩 {html.escape(d)}</span>'
        for d in info.get('decks', [])) or '<span class="pill">無擴充板</span>'

    return ('<div class="hero"><div class="hero-top">'
            '<div class="hero-emoji">🚁</div>'
            '<div class="hero-id"><h2>Crazyflie 2.x</h2>'
            '<div class="sub">{uri}</div><div>{pills}</div></div></div>'
            '<div class="specs">{specs}</div></div>').format(
                uri=html.escape(info.get('uri', '?')), pills=pills, specs=specs)


def write_report(rows, uri, reports_dir, info=None):
    """把這次檢查結果寫成自包含 HTML 報告，回傳檔案路徑。"""
    os.makedirs(reports_dir, exist_ok=True)
    now = datetime.datetime.now()
    stamp = now.strftime('%Y-%m-%d %H:%M:%S')
    fname = 'preflight_' + now.strftime('%Y%m%d_%H%M%S') + '.html'
    path = os.path.join(reports_dir, fname)

    badge_word = {OK: 'PASS', WARN: 'WARN', FAIL: 'FAIL', NA: 'N/A'}
    tr = []
    for label, lvl, detail in rows:
        tr.append(
            '<tr><td class="item">{l}</td>'
            '<td><span class="badge {c}">{icon} {w}</span></td>'
            '<td class="detail">{d}</td></tr>'.format(
                l=html.escape(label), c=lvl, icon=ICON[lvl],
                w=badge_word[lvl], d=html.escape(detail)))

    lvl, title, items = verdict(rows)
    v_dot = {OK: '🟢', WARN: '🟡', FAIL: '🔴'}[lvl]
    v_sub = {
        OK: '所有項目通過，記得程式裡要 send_arming_request(True)。',
        WARN: '注意項目：' + '、'.join(items) + '（多半充電後即轉綠）。',
        FAIL: '必須先解決：' + '、'.join(items) + '。',
    }[lvl]

    # 只對有問題（WARN/FAIL）且有建議的項目列出排除說明
    advice_items = []
    for label, lv, _ in rows:
        if lv in (WARN, FAIL) and label in ADVICE:
            advice_items.append(
                '<li><b>{l}</b>：{a}</li>'.format(
                    l=html.escape(label), a=html.escape(ADVICE[label])))
    advice_block = ''
    if advice_items:
        advice_block = ('<div class="advice"><h3>🔧 排除建議</h3><ul>'
                        + ''.join(advice_items) + '</ul></div>')

    content = HTML_TEMPLATE.format(
        timestamp=stamp, uri=html.escape(uri),
        hero_block=_hero_html(info),
        v_cls=lvl, v_dot=v_dot, v_title=html.escape(title), v_sub=v_sub,
        table_rows='\n      '.join(tr), advice_block=advice_block)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(content)

    # 寫一份輕量 JSON 摘要（index.html 靠它彙整，不必解析 HTML）
    summary = {
        'file': fname,
        'timestamp': stamp,
        'uri': uri,
        'verdict': lvl,
        'verdict_title': title,
        'items': items,
        'counts': {
            'ok': sum(1 for _, lv, _ in rows if lv == OK),
            'warn': sum(1 for _, lv, _ in rows if lv == WARN),
            'fail': sum(1 for _, lv, _ in rows if lv == FAIL),
            'na': sum(1 for _, lv, _ in rows if lv == NA),
        },
        'device': {
            'firmware': info.get('firmware') if info else None,
            'protocol_version': info.get('protocol_version') if info else None,
            'cpu_id': info.get('cpu_id') if info else None,
            'decks': info.get('decks', []) if info else [],
        },
    }
    with open(path[:-5] + '.json', 'w', encoding='utf-8') as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    return path


INDEX_TEMPLATE = """<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Crazyflie 飛前檢查 · 報告總覽</title>
<style>
  :root {{
    --ok:#16a34a; --warn:#d97706; --fail:#dc2626; --na:#94a3b8;
    --bg:#0f172a; --card:#1e293b; --line:#334155; --text:#e2e8f0; --muted:#94a3b8;
  }}
  * {{ box-sizing:border-box; }}
  body {{ margin:0; padding:40px 16px; background:var(--bg); color:var(--text);
    font-family:-apple-system,"PingFang TC","Microsoft JhengHei",Segoe UI,sans-serif; line-height:1.6; }}
  .wrap {{ max-width:960px; margin:0 auto; }}
  header {{ text-align:center; margin-bottom:28px; }}
  header h1 {{ margin:0 0 6px; font-size:28px; }}
  header .meta {{ color:var(--muted); font-size:14px; }}
  .stats {{ display:flex; gap:16px; justify-content:center; margin:24px 0 32px; flex-wrap:wrap; }}
  .stat {{ background:var(--card); border:1px solid var(--line); border-radius:14px;
           padding:16px 24px; text-align:center; min-width:120px; }}
  .stat .n {{ font-size:32px; font-weight:800; line-height:1; }}
  .stat .l {{ color:var(--muted); font-size:13px; margin-top:6px; }}
  .stat.ok .n {{ color:#4ade80; }} .stat.warn .n {{ color:#fbbf24; }} .stat.fail .n {{ color:#f87171; }}
  table {{ width:100%; border-collapse:collapse; background:var(--card);
           border-radius:14px; overflow:hidden; border:1px solid var(--line); }}
  th,td {{ padding:14px 18px; text-align:left; border-bottom:1px solid var(--line); }}
  th {{ background:#0b1220; color:var(--muted); font-weight:600; font-size:13px;
        letter-spacing:.05em; text-transform:uppercase; }}
  tr:last-child td {{ border-bottom:none; }}
  tbody tr {{ cursor:pointer; transition:background .12s; }}
  tbody tr:hover {{ background:#243043; }}
  a {{ color:inherit; text-decoration:none; }}
  .badge {{ display:inline-block; padding:3px 12px; border-radius:999px; font-size:13px; font-weight:700; }}
  .badge.ok   {{ background:rgba(22,163,74,.2);  color:#4ade80; }}
  .badge.warn {{ background:rgba(217,119,6,.2);  color:#fbbf24; }}
  .badge.fail {{ background:rgba(220,38,38,.2);  color:#f87171; }}
  .mini {{ font-size:12px; color:var(--muted); }}
  .mini b.ok {{ color:#4ade80; }} .mini b.warn {{ color:#fbbf24; }} .mini b.fail {{ color:#f87171; }}
  .empty {{ text-align:center; color:var(--muted); padding:48px; }}
  footer {{ text-align:center; color:var(--muted); font-size:12px; margin-top:32px; }}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <h1>🚁 Crazyflie 飛前檢查 · 報告總覽</h1>
    <div class="meta">共 {total} 份報告 · 更新於 {now}</div>
  </header>

  <div class="stats">
    <div class="stat ok"><div class="n">{n_ok}</div><div class="l">🟢 READY</div></div>
    <div class="stat warn"><div class="n">{n_warn}</div><div class="l">🟡 注意</div></div>
    <div class="stat fail"><div class="n">{n_fail}</div><div class="l">🔴 禁飛</div></div>
  </div>

  {body}

  <footer>由 preflight_health_check.py 自動產生 · 點任一列開啟該份報告</footer>
</div>
</body>
</html>
"""


def build_index(reports_dir):
    """掃描 reports/ 內所有 .json 摘要，產生 index.html 總覽。回傳路徑。"""
    summaries = []
    for jp in glob.glob(os.path.join(reports_dir, 'preflight_*.json')):
        try:
            with open(jp, encoding='utf-8') as f:
                summaries.append(json.load(f))
        except Exception:
            continue
    # 新到舊（檔名含時間戳，可直接字串排序）
    summaries.sort(key=lambda s: s.get('file', ''), reverse=True)

    dot = {OK: '🟢', WARN: '🟡', FAIL: '🔴', NA: '—'}
    word = {OK: 'READY', WARN: '注意', FAIL: '禁飛'}
    n_ok = sum(1 for s in summaries if s.get('verdict') == OK)
    n_warn = sum(1 for s in summaries if s.get('verdict') == WARN)
    n_fail = sum(1 for s in summaries if s.get('verdict') == FAIL)

    if summaries:
        rows_html = []
        for s in summaries:
            v = s.get('verdict', NA)
            c = s.get('counts', {})
            items = '、'.join(s.get('items', [])) or '—'
            rows_html.append(
                '<tr onclick="location.href=\'{f}\'">'
                '<td><a href="{f}">{ts}</a></td>'
                '<td><span class="badge {v}">{d} {w}</span></td>'
                '<td>{items}</td>'
                '<td class="mini"><b class="ok">{ok}✓</b> · '
                '<b class="warn">{wn}!</b> · <b class="fail">{fl}✗</b></td></tr>'.format(
                    f=html.escape(s.get('file', '#')),
                    ts=html.escape(s.get('timestamp', '?')),
                    v=v, d=dot.get(v, '—'), w=word.get(v, '?'),
                    items=html.escape(items),
                    ok=c.get('ok', 0), wn=c.get('warn', 0), fl=c.get('fail', 0)))
        body = ('<table><thead><tr><th>時間</th><th>結論</th><th>注意項目</th>'
                '<th>明細</th></tr></thead><tbody>'
                + '\n'.join(rows_html) + '</tbody></table>')
    else:
        body = '<div class="empty">尚無報告。跑一次 preflight_health_check.py 就會出現。</div>'

    now = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    content = INDEX_TEMPLATE.format(
        total=len(summaries), now=now,
        n_ok=n_ok, n_warn=n_warn, n_fail=n_fail, body=body)
    path = os.path.join(reports_dir, 'index.html')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(content)
    return path


def main():
    cflib.crtp.init_drivers()
    rows = []

    # 給 cflib 一個可寫的 TOC 快取目錄，消除「Could not save cache」雜訊並加速連線
    cache_dir = os.path.expanduser('~/.cache/cfclient')
    os.makedirs(cache_dir, exist_ok=True)

    with console.status(f'[cyan]連線中 {URI} …', spinner='dots'):
        try:
            cf = Crazyflie(rw_cache=cache_dir)
            scf = SyncCrazyflie(URI, cf=cf)
            scf.open_link()
        except Exception as e:
            console.print(Panel(f'❌ 連不上 {URI}\n{e}\n\n'
                                '請確認：無人機已開機、Crazyradio 已插上、URI 正確、'
                                'cfclient 沒有佔用連線。',
                                style='bold red', title='連線失敗'))
            sys.exit(1)

    try:
        console.print(f'[green]✅ 已連線[/] {URI}\n')

        # 設備資訊（韌體 / protocol / CPU ID / deck …）
        with console.status('[cyan]讀取設備資訊 …', spinner='dots'):
            info = device_info.collect(scf)
        render_device(info)

        flow = check_decks(cf, rows)
        check_battery(scf, rows)
        check_attitude(scf, rows)
        check_kalman(scf, rows, flow)
        check_range(scf, rows, flow)
        check_supervisor(scf, rows)

        render(rows)

        # 專案根目錄下的 reports/（本檔在 src/，往上一層）
        reports_dir = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'reports')
        path = write_report(rows, URI, reports_dir, info)
        index = build_index(reports_dir)
        console.print(f'\n📄 報告：[cyan]{path}[/]')
        console.print(f'📊 總覽：[cyan]{index}[/]')
    finally:
        scf.close_link()


if __name__ == '__main__':
    main()
