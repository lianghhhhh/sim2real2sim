#!/usr/bin/env python3
"""【主電腦】env_cameras_real.yaml 的讀寫 (校正工具共用)。不需要 ROS。

格式跟 car_loc_multicam/config/env_cameras.yaml 一樣 (car_loc_multicam.camera_model.load_cameras
讀得懂), 只是外參用 OpenCV 的 rvec / tvec:

    width: 1456
    height: 1088
    cameras:
      - name: env_cam_0
        fx: 812.3          # 內參: tools/calib_intrinsics.py 寫的
        fy: 812.1
        cx: 727.4
        cy: 545.0
        fisheye_k: [k1, k2, k3, k4]
        rvec: [..]         # 外參: tools/calib_extrinsics.py 寫的 (世界 -> 相機, solvePnP 的慣例)
        tvec: [..]
        calib: {...}       # 校正的紀錄 (誤差、日期、用了幾張 / 幾個點), 程式不讀

寫回去時整個檔案重新產生 (註解只留檔頭), 所以**別手改這個檔案的註解**; 數字可以手改。
"""
from __future__ import annotations

import datetime
import os
import sys

HEADER = """# 實體環境相機的內外參 (樹莓派的 ROI、車上的融合都讀這個檔)。由主電腦的校正工具產生 / 更新:
#   內參 (fx fy cx cy fisheye_k): src/env_cam/main_pc/tools/calib_intrinsics.py
#   外參 (rvec tvec, OpenCV solvePnP: p_cam = R(rvec) p_world + tvec): .../calib_extrinsics.py
# 世界座標 = LiDAR 地圖的 map 座標 (Nav2 / 融合用的那個), z = 地板。
# 還沒校正的相機用 usd_quat_wxyz + position (從 Isaac 的配置抄來的) 先頂著, 只能拿來跑流程。
# 改了之後要同步到樹莓派與車上: src/env_cam/main_pc/setup/pis.sh deploy 與 pis.sh car-sync
"""


def ensure_import_path():
    """讓 tools 在沒有 colcon 的地方 import 得到 car_loc_multicam 與樹莓派的 env_cam_pi
    (ROI 畫布、檔名格式要跟樹莓派用同一份程式)。"""
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.abspath(os.path.join(here, '..', '..', '..'))       # <repo>/src
    for p in (os.path.join(src, 'car_loc_multicam'), os.path.join(src, 'car_loc_camera'),
              os.path.join(src, 'env_cam', 'pi')):
        if p not in sys.path:
            sys.path.insert(0, p)


def default_cameras_path():
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.abspath(os.path.join(here, '..', '..', 'config', 'env_cameras_real.yaml'))


def load(path):
    import yaml
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def find_cam(cfg, name, create=True):
    for c in cfg.setdefault('cameras', []):
        if c.get('name') == name:
            return c
    if not create:
        raise KeyError(name)
    c = {'name': name}
    cfg['cameras'].append(c)
    return c


def _fmt(v):
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, float):
        return f'{v:.10g}'
    if isinstance(v, (list, tuple)):
        return '[' + ', '.join(_fmt(x) for x in v) + ']'
    if isinstance(v, dict):
        return '{' + ', '.join(f'{k}: {_fmt(x)}' for k, x in v.items()) + '}'
    if isinstance(v, str):
        return v if v and all(ch.isalnum() or ch in '_-./:' for ch in v) else repr(v)
    return str(v)


ORDER = ['name', 'enabled', 'image_topic', 'detection_topic', 'fx', 'fy', 'cx', 'cy',
         'fisheye_k', 'rvec', 'tvec', 'position', 'usd_quat_wxyz', 'usd_rotate_zx_deg', 'calib']


def save(path, cfg):
    lines = [HEADER.rstrip('\n')]
    for k, v in cfg.items():
        if k != 'cameras':
            lines.append(f'{k}: {_fmt(v)}')
    lines.append('cameras:')
    for c in cfg.get('cameras', []):
        keys = [k for k in ORDER if k in c] + [k for k in c if k not in ORDER]
        first = True
        for k in keys:
            lines.append(('  - ' if first else '    ') + f'{k}: {_fmt(c[k])}')
            first = False
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    os.replace(tmp, path)


def stamp():
    return datetime.datetime.now().strftime('%Y-%m-%d %H:%M')
