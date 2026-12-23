#!/usr/bin/env python3
"""樹莓派端的小工具。不需要 ROS。

* `use_repo_packages()`      樹莓派上沒有 colcon 裝好的 car_loc_multicam / car_loc_camera,
                             直接把原始碼目錄加進 sys.path (它們的幾何模型與 YOLO 包裝不依賴 ROS)
* `sensor_to_realtime_ns()`  libcamera 的 SensorTimestamp -> 系統時鐘 (chrony / PTP 對到主電腦) 的曝光時刻
UDP 訊息格式在 udp_protocol.py。
"""
from __future__ import annotations

import os
import sys
import time


def repo_src_dir() -> str:
    """這個檔案在 <repo>/src/env_cam/pi/env_cam_pi/common.py -> <repo>/src"""
    return os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))


def config_dir() -> str:
    """共用設定檔 (env_cameras_real.yaml, car_model_real.yaml) 的資料夾。

    repo 裡: src/env_cam/config; 樹莓派上: ~/env_cam/config (env_cam_pi 的上一層)。
    """
    here = os.path.dirname(os.path.abspath(__file__))
    for c in (os.path.join(here, '..', 'config'), os.path.join(here, '..', '..', 'config')):
        if os.path.isdir(c):
            return os.path.abspath(c)
    return os.path.abspath(os.path.join(here, '..', 'config'))


def use_repo_packages():
    """讓 `import car_loc_multicam.car_model` 在沒有 colcon 的地方也能用。

    已經 import 得到就什麼都不做。找原始碼的順序: 環境變數 ENV_CAM_SRC -> <repo>/src。
    """
    try:
        import car_loc_multicam.car_model  # noqa: F401
        return
    except ImportError:
        pass
    root = os.environ.get('ENV_CAM_SRC') or repo_src_dir()
    for pkg in ('car_loc_multicam', 'car_loc_camera'):
        p = os.path.join(root, pkg)
        if os.path.isdir(os.path.join(p, pkg)) and p not in sys.path:
            sys.path.insert(0, p)


def sensor_to_realtime_ns(sensor_ns: int, exposure_us: float = 0.0,
                          exposure_frac: float = -0.5) -> int:
    """libcamera 的 SensorTimestamp (開機後的時鐘, ns) -> 系統時鐘的「曝光中點」(ns)。

    * SensorTimestamp 的時鐘是 CLOCK_BOOTTIME (libcamera 的定義)。樹莓派不會休眠,
      它跟 CLOCK_MONOTONIC 一樣; 用 BOOTTIME 比較保險。
    * 系統時鐘 (CLOCK_REALTIME) 由 chrony 對到主電腦 (PTP=on 時是 phc2sys) —— 每一幀都重新量
      兩個時鐘的差, chrony 在微調、甚至跳時鐘時也跟得上。
    * exposure_frac: 時戳代表的是曝光的哪一點。樹莓派的 SensorTimestamp 是「開始讀出」
      (frame start) 的時刻 = 全域快門曝光**結束**, 所以曝光中點 = 時戳 - 曝光/2 (預設 -0.5)。
      **這一點沒有在實機上驗證過**; 曝光 3 ms 時猜錯也只差 1.5 ms (車速 1 m/s = 1.5 mm)。
    """
    off = time.clock_gettime_ns(time.CLOCK_REALTIME) - time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    return int(sensor_ns + off + exposure_frac * float(exposure_us) * 1000.0)
