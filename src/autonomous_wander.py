#!/usr/bin/env python3
"""自主避障漫遊 —— 自己往前飛，前方遇障礙就轉向繞開。

行為很簡單但效果明顯：持續向前巡航，Multi-ranger 偵測到前方有牆/障礙就
停下、選擇較空曠的一側轉向，再繼續前進。展示自主感知 + 決策。

需要：Flow deck v2 + Multi-ranger deck。
Ctrl-C 或上方蓋手 → 安全降落。
"""
import time

from cflib.positioning.motion_commander import MotionCommander
from cflib.utils.multiranger import Multiranger

from _common import connect, arm, reset_estimator

HEIGHT = 0.4
CRUISE = 0.3          # 前進巡航速度（m/s）
FRONT_STOP = 0.5      # 前方 0.5 m 內視為障礙
SIDE_CLEAR = 0.5      # 側向超過 0.5 m 才算「夠空可轉」
TURN_DEG = 45         # 每次轉向角度
TOP_LAND = 0.2


def main():
    scf = connect()
    try:
        reset_estimator(scf)
        arm(scf)
        with MotionCommander(scf, default_height=HEIGHT) as mc:
            print(f'起飛到 {HEIGHT} m，開始自主漫遊。Ctrl-C 或上方蓋手降落。')
            with Multiranger(scf) as mr:
                while True:
                    if mr.up is not None and mr.up < TOP_LAND:
                        print('偵測到上方蓋手，降落。')
                        break

                    front = mr.front
                    if front is not None and front < FRONT_STOP:
                        # 前方有障礙：挑較空的一側轉
                        mc.stop()
                        left = mr.left if mr.left is not None else 0
                        right = mr.right if mr.right is not None else 0
                        if left >= right and left > SIDE_CLEAR:
                            print(f'前方障礙 {front:.2f}m → 左轉')
                            mc.turn_left(TURN_DEG)
                        elif right > SIDE_CLEAR:
                            print(f'前方障礙 {front:.2f}m → 右轉')
                            mc.turn_right(TURN_DEG)
                        else:
                            # 兩側都堵 → 掉頭
                            print(f'前方障礙 {front:.2f}m，兩側皆堵 → 掉頭')
                            mc.turn_right(180)
                    else:
                        # 前方淨空，續航前進
                        mc.start_linear_motion(CRUISE, 0, 0)
                    time.sleep(0.1)
    except KeyboardInterrupt:
        print('\n中止，降落。')
    finally:
        scf.close_link()


if __name__ == '__main__':
    main()
