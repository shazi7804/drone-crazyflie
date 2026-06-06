#!/usr/bin/env python3
"""蒐集 Crazyflie 的設備資訊（韌體 / protocol / CPU ID / deck / sensor）。

全程防禦式：不同韌體版本的 param TOC 不一定有同樣的欄位，
讀不到就略過，絕不讓飛前檢查因為抓資訊失敗而中斷。
"""
import threading


def _try(cf, param, cast=None):
    """讀一個 param，讀不到回 None。"""
    try:
        v = cf.param.get_value(param)
        return cast(v) if cast else v
    except Exception:
        return None


def _fetch_protocol(cf, timeout=3.0):
    """platform 的 protocol 版本是 callback 式，用 Event 等它回來。"""
    done = threading.Event()

    def _cb():
        done.set()

    try:
        cf.platform.fetch_platform_informations(_cb)
        done.wait(timeout)
    except Exception:
        pass
    try:
        v = cf.platform.get_protocol_version()
        return v if v is not None and v >= 0 else None
    except Exception:
        return None


def _firmware_version(cf):
    """組出韌體 git 版本字串：revision0(32b) + revision1(16b)，modified 表示有未提交改動。"""
    r0 = _try(cf, 'firmware.revision0', int)
    r1 = _try(cf, 'firmware.revision1', int)
    modified = _try(cf, 'firmware.modified', int)
    if r0 is None:
        return None
    rev = f'{r0:08x}'
    if r1:
        rev += f'{r1:04x}'
    if modified:
        rev += ' (modified)'
    return rev


def _cpu_id(cf):
    """STM32 96-bit 唯一序號：cpu.id0/id1/id2 各 32 bit。"""
    parts = [_try(cf, f'cpu.id{i}', int) for i in range(3)]
    if all(p is not None for p in parts):
        return ':'.join(f'{p:08X}' for p in parts)
    return None


def _toc_groups(cf):
    """param TOC 裡實際存在的群組（用來顯示這台認得哪些子系統 / sensor）。"""
    try:
        return sorted(cf.param.toc.toc.keys())
    except Exception:
        return []


def collect(scf):
    """回傳一個 dict，盡量蒐集這台 Crazyflie 的設備資訊。"""
    cf = scf.cf
    groups = _toc_groups(cf)

    # deck 偵測（同 preflight 用的 param）
    deck_params = {
        'Flow deck v2': 'deck.bcFlow2',
        'Multi-ranger': 'deck.bcMultiranger',
        'Z-ranger v2': 'deck.bcZRanger2',
        'LED-ring': 'deck.bcLedRing',
        'Lighthouse': 'deck.bcLighthouse4',
        'AI-deck': 'deck.bcAI',
        'Loco (UWB)': 'deck.bcDWM1000',
    }
    decks = [name for name, p in deck_params.items() if _try(cf, p) == '1']

    # sensor 子系統（依 TOC 群組推斷，不同韌體命名可能不同）
    sensor_groups = [g for g in groups
                     if g.startswith('imu') or g in ('motion', 'health', 'kalman')]

    try:
        n_params = sum(len(v) for v in cf.param.toc.toc.values())
    except Exception:
        n_params = None
    try:
        n_logs = sum(len(v) for v in cf.log.toc.toc.values())
    except Exception:
        n_logs = None

    return {
        'uri': getattr(cf, 'link_uri', None) or '?',
        'protocol_version': _fetch_protocol(cf),
        'firmware': _firmware_version(cf),
        'cpu_id': _cpu_id(cf),
        'pitch_roll_type': _try(cf, 'system.taskDump'),  # 佔位，通常 None
        'decks': decks,
        'sensor_groups': sensor_groups,
        'param_groups': groups,
        'n_params': n_params,
        'n_logs': n_logs,
        'cflib': _cflib_version(),
    }


def _cflib_version():
    try:
        from importlib.metadata import version
        return version('cflib')
    except Exception:
        return None
