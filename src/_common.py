"""共用工具：連線、arming、緊急安全處理。

所有進階飛行腳本共用這裡的 connect_and_arm()，確保：
- 統一的 URI 來源（CFLIB_URI 環境變數，預設 radio://0/80/2M）
- 連線前初始化驅動、給一個可寫的 TOC 快取目錄
- 新韌體起飛前一定要 send_arming_request(True)，否則馬達不會轉
"""
import os
import sys
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.utils import uri_helper

URI = uri_helper.uri_from_env(default='radio://0/80/2M')


def connect(uri=URI):
    """初始化驅動並開啟連線，回傳已連上的 SyncCrazyflie。連不上就退出。"""
    cflib.crtp.init_drivers()
    cache_dir = os.path.expanduser('~/.cache/cfclient')
    os.makedirs(cache_dir, exist_ok=True)
    try:
        scf = SyncCrazyflie(uri, cf=Crazyflie(rw_cache=cache_dir))
        scf.open_link()
    except Exception as e:
        print(f'❌ 連不上 {uri}：{e}')
        print('   請確認：無人機已開機、Crazyradio 已插上、cfclient 沒佔用連線。')
        sys.exit(1)
    print(f'✅ 已連線 {uri}')
    return scf


def arm(scf):
    """送出 arming 請求；新韌體不 arm 不會起飛。"""
    try:
        scf.cf.platform.send_arming_request(True)
        time.sleep(1.0)
    except Exception as e:
        # 舊韌體沒有這個介面，忽略即可
        print(f'（arming 介面不可用，略過：{e}）')


def reset_estimator(scf):
    """重設 Kalman 估計器並等它收斂——飛 Flow deck 定位任務前的標準動作。"""
    cf = scf.cf
    cf.param.set_value('kalman.resetEstimation', '1')
    time.sleep(0.1)
    cf.param.set_value('kalman.resetEstimation', '0')
    time.sleep(2.0)
