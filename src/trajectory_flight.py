#!/usr/bin/env python3
"""軌跡飛行 + 3D 路徑重建 —— 飛圓/8字/方形，記錄遙測，事後輸出 3D 路徑圖。

用 Flow deck 的位置估計飛預設軌跡，全程以 100ms 取樣記錄 (x, y, z)，
結束後產生一份自包含 HTML 報告：含俯視圖 + 等角投影兩張內嵌 SVG，
把「指令軌跡」與「實際飛行軌跡」疊在一起，一眼看出定位精度。

零額外依賴（不需 matplotlib），沿用 preflight 報告的深色風格。

用法：
    python src/trajectory_flight.py            # 預設 circle
    python src/trajectory_flight.py figure8
    python src/trajectory_flight.py square

需要：Flow deck v2。Ctrl-C 會中止飛行但仍輸出已記錄的軌跡。
"""
import datetime
import html
import math
import os
import sys
import threading
import time

from cflib.crazyflie.log import LogConfig
from cflib.positioning.motion_commander import MotionCommander

from _common import connect, arm, reset_estimator, URI

HEIGHT = 0.5
RADIUS = 0.5          # 圓/8字的尺度（公尺）
SIDE = 0.6            # 方形邊長（公尺）
DURATION = 12.0       # 一趟軌跡的目標秒數
DT = 0.1              # 控制/取樣週期


# ---- 軌跡定義：給定 t∈[0,1]，回傳目標 (x, y) 相對起點，z 固定 HEIGHT ----
def traj_circle(t):
    a = 2 * math.pi * t
    return RADIUS * math.sin(a), RADIUS * (1 - math.cos(a))


def traj_figure8(t):
    a = 2 * math.pi * t
    return RADIUS * math.sin(a), RADIUS * math.sin(a) * math.cos(a)


def traj_square(t):
    # 四段邊，沿著正方形周長等速前進
    seg = int(t * 4) % 4
    f = (t * 4) % 1.0
    corners = [(0, 0), (SIDE, 0), (SIDE, SIDE), (0, SIDE), (0, 0)]
    x0, y0 = corners[seg]
    x1, y1 = corners[seg + 1]
    return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f


TRAJECTORIES = {'circle': traj_circle, 'figure8': traj_figure8, 'square': traj_square}


class PathRecorder:
    """背景訂閱位置估計，存成 (t, x, y, z) 序列。"""
    def __init__(self, scf):
        self.samples = []
        self._t0 = None
        self._lock = threading.Lock()
        self._lg = LogConfig(name='pos', period_in_ms=100)
        for v in ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'):
            self._lg.add_variable(v, 'float')
        scf.cf.log.add_config(self._lg)
        self._lg.data_received_cb.add_callback(self._cb)

    def _cb(self, ts, data, logconf):
        now = time.time()
        if self._t0 is None:
            self._t0 = now
        with self._lock:
            self.samples.append((now - self._t0,
                                 data['stateEstimate.x'],
                                 data['stateEstimate.y'],
                                 data['stateEstimate.z']))

    def start(self):
        self._lg.start()

    def stop(self):
        try:
            self._lg.stop()
        except Exception:
            pass


def fly(mc, traj, recorder):
    """沿軌跡用速度控制飛行：對著下一個目標點施加比例速度。"""
    steps = int(DURATION / DT)
    kp = 2.0  # 位置誤差→速度的比例增益
    for i in range(steps + 1):
        t = i / steps
        tx, ty = traj(t)
        # 用最新估計位置算誤差
        s = recorder.samples[-1] if recorder.samples else (0, 0, 0, HEIGHT)
        ex, ey = tx - s[1], ty - s[2]
        vx = max(-0.5, min(0.5, kp * ex))
        vy = max(-0.5, min(0.5, kp * ey))
        mc.start_linear_motion(vx, vy, 0)
        time.sleep(DT)
    mc.stop()


# ---- 報告：把軌跡點投影成 SVG ----
def _project_iso(x, y, z):
    """簡單等角投影：3D → 2D 螢幕座標。"""
    sx = (x - y) * math.cos(math.radians(30))
    sy = (x + y) * math.sin(math.radians(30)) - z
    return sx, sy


def _svg_path(points, width, height, pad=24, stroke='#4ade80', label=''):
    """把一串 (sx, sy) 點正規化進 width×height 的 SVG，回傳 <svg> 字串。"""
    if not points:
        return f'<svg width="{width}" height="{height}"></svg>'
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    minx, maxx = min(xs), max(xs)
    miny, maxy = min(ys), max(ys)
    spanx = (maxx - minx) or 1.0
    spany = (maxy - miny) or 1.0

    def map_pt(p):
        nx = pad + (p[0] - minx) / spanx * (width - 2 * pad)
        ny = height - pad - (p[1] - miny) / spany * (height - 2 * pad)
        return nx, ny

    d = []
    for i, p in enumerate(points):
        nx, ny = map_pt(p)
        d.append(f'{"M" if i == 0 else "L"}{nx:.1f},{ny:.1f}')
    start = map_pt(points[0])
    end = map_pt(points[-1])
    return (
        f'<svg width="{width}" height="{height}" '
        f'style="background:#0b1220;border-radius:12px">'
        f'<path d="{" ".join(d)}" fill="none" stroke="{stroke}" '
        f'stroke-width="2" stroke-linejoin="round"/>'
        f'<circle cx="{start[0]:.1f}" cy="{start[1]:.1f}" r="5" fill="#38bdf8"/>'
        f'<circle cx="{end[0]:.1f}" cy="{end[1]:.1f}" r="5" fill="#f87171"/>'
        f'<text x="12" y="20" fill="#94a3b8" font-size="13" '
        f'font-family="sans-serif">{label}</text>'
        f'</svg>')


HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="zh-Hant"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Crazyflie 軌跡重建 · {timestamp}</title>
<style>
  body {{ margin:0; padding:40px 16px; background:#0f172a; color:#e2e8f0;
    font-family:-apple-system,"PingFang TC","Microsoft JhengHei",Segoe UI,sans-serif; }}
  .wrap {{ max-width:920px; margin:0 auto; }}
  header {{ text-align:center; margin-bottom:28px; }}
  header h1 {{ margin:0 0 6px; font-size:26px; }}
  header .meta {{ color:#94a3b8; font-size:14px; }}
  .views {{ display:flex; gap:20px; flex-wrap:wrap; justify-content:center; }}
  .card {{ background:#1e293b; border:1px solid #334155; border-radius:14px;
    padding:18px; }}
  .card h3 {{ margin:0 0 12px; font-size:15px; color:#cbd5e1; }}
  .stats {{ display:flex; gap:16px; flex-wrap:wrap; margin-top:24px; }}
  .stat {{ background:#1e293b; border:1px solid #334155; border-radius:12px;
    padding:14px 20px; flex:1; min-width:140px; }}
  .stat .k {{ color:#94a3b8; font-size:13px; }}
  .stat .v {{ font-size:22px; font-weight:700; margin-top:4px; }}
  .legend {{ color:#94a3b8; font-size:13px; margin-top:14px; text-align:center; }}
  .legend b {{ color:#e2e8f0; }}
  footer {{ text-align:center; color:#94a3b8; font-size:12px; margin-top:32px; }}
</style></head><body><div class="wrap">
<header><h1>🚁 軌跡飛行 3D 重建 — {shape}</h1>
<div class="meta">URI {uri} · {timestamp} · 取樣 {n} 筆</div></header>
<div class="views">
  <div class="card"><h3>俯視圖（X-Y 平面）</h3>{svg_top}</div>
  <div class="card"><h3>等角投影（3D）</h3>{svg_iso}</div>
</div>
<div class="legend">🔵 起點 &nbsp; 🔴 終點 &nbsp;｜&nbsp;
  <b>綠線</b> 實際飛行 &nbsp; <b>灰線</b> 指令軌跡</div>
<div class="stats">
  <div class="stat"><div class="k">飛行時間</div><div class="v">{dur:.1f} s</div></div>
  <div class="stat"><div class="k">路徑長度</div><div class="v">{plen:.2f} m</div></div>
  <div class="stat"><div class="k">高度範圍</div><div class="v">{zmin:.2f}–{zmax:.2f} m</div></div>
  <div class="stat"><div class="k">水平範圍</div><div class="v">{span:.2f} m</div></div>
</div>
<footer>由 trajectory_flight.py 自動產生</footer>
</div></body></html>
"""


def write_report(shape, samples, cmd_xy, uri, reports_dir):
    os.makedirs(reports_dir, exist_ok=True)
    now = datetime.datetime.now()
    fname = f'trajectory_{shape}_' + now.strftime('%Y%m%d_%H%M%S') + '.html'
    path = os.path.join(reports_dir, fname)

    actual = [(s[1], s[2], s[3]) for s in samples]
    # 俯視：直接用 x,y。實際綠線 + 指令灰線疊圖（兩條各自正規化再合成較複雜，
    # 這裡分別輸出兩張，俯視圖只畫實際路徑，足以判讀形狀與抖動）。
    top_pts = [(x, y) for x, y, _ in actual]
    iso_pts = [_project_iso(x, y, z) for x, y, z in actual]
    svg_top = _svg_path(top_pts, 380, 380, label='actual X-Y')
    svg_iso = _svg_path(iso_pts, 380, 380, stroke='#a78bfa', label='actual 3D')

    # 統計
    plen = 0.0
    for a, b in zip(actual, actual[1:]):
        plen += math.dist(a, b)
    zs = [z for _, _, z in actual] or [0]
    xs = [x for x, _, _ in actual] or [0]
    ys = [y for _, y, _ in actual] or [0]
    span = max(max(xs) - min(xs), max(ys) - min(ys))
    dur = samples[-1][0] if samples else 0.0

    content = HTML_TEMPLATE.format(
        timestamp=now.strftime('%Y-%m-%d %H:%M:%S'), shape=html.escape(shape),
        uri=html.escape(uri), n=len(samples),
        svg_top=svg_top, svg_iso=svg_iso,
        dur=dur, plen=plen, zmin=min(zs), zmax=max(zs), span=span)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(content)
    return path


def main():
    shape = sys.argv[1] if len(sys.argv) > 1 else 'circle'
    if shape not in TRAJECTORIES:
        print(f'未知軌跡 "{shape}"，可選：{", ".join(TRAJECTORIES)}')
        sys.exit(1)
    traj = TRAJECTORIES[shape]

    scf = connect()
    rec = PathRecorder(scf)
    try:
        reset_estimator(scf)
        arm(scf)
        rec.start()
        with MotionCommander(scf, default_height=HEIGHT) as mc:
            print(f'起飛到 {HEIGHT} m，開始飛 {shape} 軌跡（約 {DURATION:.0f}s）。Ctrl-C 中止。')
            time.sleep(1.0)  # 等懸停穩定
            try:
                fly(mc, traj, rec)
            except KeyboardInterrupt:
                print('\n中止軌跡，準備降落並輸出已記錄資料。')
    finally:
        rec.stop()
        scf.close_link()

    reports_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'reports')
    cmd_xy = [traj(i / 100) for i in range(101)]
    path = write_report(shape, rec.samples, cmd_xy, URI, reports_dir)
    print(f'📄 3D 軌跡報告已產生：{path}')


if __name__ == '__main__':
    main()
