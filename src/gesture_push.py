#!/usr/bin/env python3
"""手勢互動推走 —— 用 Multi-ranger 五向測距，手靠近哪一面就往反方向退。

像被你的手「推」著走：手伸到前方它就後退、伸到左邊它就右移。
全程低速、定高 0.3 m，最安全的炫技 demo。

需要：Flow deck v2（定高/定位）+ Multi-ranger deck（五向測距）。
按 Ctrl-C 或把手從上方蓋下來都會安全降落。
"""
import time

from cflib.positioning.motion_commander import MotionCommander
from cflib.utils.multiranger import Multiranger

from _common import connect, arm, reset_estimator

HEIGHT = 0.3          # 懸停高度（公尺）
TRIGGER = 0.4         # 手在 0.4 m 內就觸發閃避
VELOCITY = 0.4        # 閃避速度（m/s）
TOP_LAND = 0.2        # 上方 0.2 m 內偵測到 → 視為「蓋手降落」


def avoid_velocity(distance):
    """距離越近、反推速度越大；超過觸發範圍回 0。"""
    if distance is None or distance > TRIGGER:
        return 0.0
    return VELOCITY


def main():
    scf = connect()
    try:
        reset_estimator(scf)
        arm(scf)
        with MotionCommander(scf, default_height=HEIGHT) as mc:
            print(f'起飛到 {HEIGHT} m。把手靠近任一面來推它；上方蓋手或 Ctrl-C 降落。')
            with Multiranger(scf) as mr:
                while True:
                    # 上方有東西靠近 → 結束降落
                    if mr.up is not None and mr.up < TOP_LAND:
                        print('偵測到上方蓋手，降落。')
                        break

                    # 前後左右：手在哪邊，就往反方向退
                    vx = avoid_velocity(mr.back) - avoid_velocity(mr.front)
                    vy = avoid_velocity(mr.left) - avoid_velocity(mr.right)
                    mc.start_linear_motion(vx, vy, 0)
                    time.sleep(0.1)
    except KeyboardInterrupt:
        print('\n中止，降落。')
    finally:
        scf.close_link()


if __name__ == '__main__':
    main()
