#!/usr/bin/env python3
"""電子圍欄保護 —— 設定一個安全飛行盒，飛出邊界就自動拉回，超出硬限就降落。

用 Flow deck 的位置估計（stateEstimate.x/y/z）即時監控。盒子分兩層：
- 軟邊界（SOFT_*）：超出就朝中心施加修正速度，把它「推」回來
- 硬邊界（HARD_*）：超出代表失控，立即降落

可單獨跑（懸停 + 圍欄守護），也可當其他場景的安全外殼參考實作。
Ctrl-C 安全降落。
"""
import time

from cflib.crazyflie.log import LogConfig
from cflib.positioning.motion_commander import MotionCommander

from _common import connect, arm, reset_estimator

HEIGHT = 0.4
# 以起飛點為原點的水平安全盒（公尺）
SOFT_XY = 0.6         # 超過此半徑 → 修正拉回
HARD_XY = 1.0         # 超過此半徑 → 立即降落
HARD_Z = 1.2          # 高度硬上限
CORRECT_V = 0.3       # 拉回速度（m/s）


class PositionMonitor:
    """背景訂閱位置估計，最新值放在 self.x/y/z。"""
    def __init__(self, scf):
        self.x = self.y = self.z = 0.0
        self._lg = LogConfig(name='pos', period_in_ms=100)
        for v in ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'):
            self._lg.add_variable(v, 'float')
        scf.cf.log.add_config(self._lg)
        self._lg.data_received_cb.add_callback(self._cb)

    def _cb(self, ts, data, logconf):
        self.x = data['stateEstimate.x']
        self.y = data['stateEstimate.y']
        self.z = data['stateEstimate.z']

    def start(self):
        self._lg.start()

    def stop(self):
        try:
            self._lg.stop()
        except Exception:
            pass


def main():
    scf = connect()
    mon = PositionMonitor(scf)
    try:
        reset_estimator(scf)
        arm(scf)
        mon.start()
        with MotionCommander(scf, default_height=HEIGHT) as mc:
            print(f'起飛到 {HEIGHT} m。軟圍欄 ±{SOFT_XY}m、硬圍欄 ±{HARD_XY}m。')
            print('試著（用手推/吹）讓它漂移出軟邊界，看它自己拉回。Ctrl-C 降落。')
            while True:
                x, y, z = mon.x, mon.y, mon.z
                r = (x * x + y * y) ** 0.5

                # 硬邊界：失控，立即降落
                if r > HARD_XY or z > HARD_Z:
                    print(f'⚠️ 超出硬圍欄 (r={r:.2f}m, z={z:.2f}m)，立即降落！')
                    break

                # 軟邊界：朝原點施加修正速度
                if r > SOFT_XY and r > 1e-3:
                    vx = -CORRECT_V * x / r
                    vy = -CORRECT_V * y / r
                    print(f'拉回中 r={r:.2f}m → v=({vx:+.2f},{vy:+.2f})')
                    mc.start_linear_motion(vx, vy, 0)
                else:
                    mc.stop()  # 盒內：穩定懸停
                time.sleep(0.1)
    except KeyboardInterrupt:
        print('\n中止，降落。')
    finally:
        mon.stop()
        scf.close_link()


if __name__ == '__main__':
    main()
