#!/usr/bin/env python3
"""Crazyflie 2.1+ 飛前健康檢查 — 用 rich 表格一次列出所有狀態。

改進重點：
- 讀韌體 supervisor（canFly / canBeArmed / isTumbled …），用韌體自己的判斷而非自行猜測
- Kalman 估計器收斂度檢查（裝 Flow deck 時起飛前必看）
- 每項數值多筆取樣，避免單筆抖動誤判
- 連線逾時與友善錯誤處理，不會直接崩潰
"""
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


def render(rows):
    table = Table(box=box.ROUNDED, show_header=True, header_style='bold cyan',
                  title='🚁 Crazyflie 2.1+ 飛前健康檢查', title_style='bold')
    table.add_column('項目', style='bold', width=16)
    table.add_column('狀態', justify='center', width=4)
    table.add_column('數值 / 說明')
    for label, lvl, detail in rows:
        table.add_row(label, ICON[lvl], f'[{STYLE[lvl]}]{detail}[/]')
    console.print(table)

    # 結論直接從各列等級彙總：有 FAIL→紅，有 WARN→黃，全綠→綠
    fails = [label for label, lvl, _ in rows if lvl == FAIL]
    warns = [label for label, lvl, _ in rows if lvl == WARN]
    if fails:
        body = '🔴  禁止起飛 — 以下項目必須先解決：\n   ❌ ' + '、'.join(fails)
        console.print(Panel(body, style='bold red', box=box.HEAVY))
    elif warns:
        body = ('🟡  可起飛但有注意事項：\n   🟡 ' + '、'.join(warns) +
                '\n（多半是電量偏低 / canBeArmed=0，充電後通常轉綠）')
        console.print(Panel(body, style='bold yellow', box=box.HEAVY))
    else:
        console.print(Panel('🟢  READY TO FLY\n記得程式裡要 send_arming_request(True)',
                            style='bold green', box=box.HEAVY))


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

        flow = check_decks(cf, rows)
        check_battery(scf, rows)
        check_attitude(scf, rows)
        check_kalman(scf, rows, flow)
        check_range(scf, rows, flow)
        check_supervisor(scf, rows)

        render(rows)
    finally:
        scf.close_link()


if __name__ == '__main__':
    main()
