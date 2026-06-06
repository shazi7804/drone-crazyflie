import time
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander
from cflib.utils import uri_helper
import cflib.crtp

# 你的 Crazyflie 位址（cfclient 看到的 radio://0/80/2M）
URI = uri_helper.uri_from_env(default='radio://0/80/2M')

def main():
    cflib.crtp.init_drivers()
    with SyncCrazyflie(URI) as scf:
        with MotionCommander(scf, default_height=0.4) as mc:
            # MotionCommander 一進來就自動起飛到 0.4 公尺
            print("起飛！懸停...")
            time.sleep(3)
            print("降落...")
            # 離開 with 區塊自動降落

if __name__ == '__main__':
    main()
