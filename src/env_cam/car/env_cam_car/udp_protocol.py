#!/usr/bin/env python3
"""樹莓派 <-> 車上 的 UDP 訊息格式。不需要 ROS, 只用標準函式庫。

**這個檔案有兩份, 內容必須一模一樣**:
    src/env_cam/pi/env_cam_pi/udp_protocol.py     (樹莓派用)
    src/env_cam/car/env_cam_car/udp_protocol.py   (車上用)
改了一份就複製到另一份; src/env_cam/test/test_env_cam_real.py 會檢查兩份相同。
(分兩份是為了讓樹莓派那邊不用裝車上的 ROS package, 反之亦然。)

一個封包一則 JSON (UTF-8), 都很小 (< 1 KB), 不會被切片:

    樹莓派 -> 車   {"type": "det", "pv": 1, "cam": "env_cam_0", "t_ns": 曝光時刻 (ns, 系統時鐘),
                   "boxes": [[u1, v1, u2, v2, conf, cls], ...],   # env_cameras 的解析度, 連續像素
                   "seq": 1234, "mode": "roi" | "full" | "skip",
                   "inf_ms": 85.1, "exp_us": 3000, "host": "env-cam-0"}
    車 -> 樹莓派   {"type": "odom", "pv": 1, "t_ns": ..., "x": .., "y": .., "yaw": .., "v": .., "wz": ..}

**沒看到車也要發 (boxes = [])**: 融合節點靠它知道這台相機還活著 (跟 car_loc_multicam/bbox_msg.py 一樣)。
車上的轉接節點從收到的封包學會每台樹莓派的位址, 再把融合的位置回送給它們做 ROI,
所以兩邊都只要設定「車的 IP」一個地方。
"""
from __future__ import annotations

import json

DET_PORT = 47800        # 車上的轉接節點收框
ODOM_PORT = 47801       # 樹莓派收位置 (ROI 用)
PROTO_VERSION = 1


def split_ns(t_ns: int):
    return int(t_ns // 1_000_000_000), int(t_ns % 1_000_000_000)


def encode_det(cam: str, t_ns: int, boxes, seq: int = 0, mode: str = '',
               inf_ms: float = 0.0, exp_us: float = 0.0, host: str = '') -> bytes:
    return json.dumps({
        'type': 'det', 'pv': PROTO_VERSION, 'cam': cam, 't_ns': int(t_ns),
        'boxes': [[round(float(b[0]), 2), round(float(b[1]), 2), round(float(b[2]), 2),
                   round(float(b[3]), 2), round(float(b[4]), 4), int(b[5])] for b in boxes],
        'seq': int(seq), 'mode': mode, 'inf_ms': round(float(inf_ms), 1),
        'exp_us': round(float(exp_us)), 'host': host,
    }, separators=(',', ':')).encode('utf-8')


def encode_odom(t_ns: int, x: float, y: float, yaw: float, v: float, wz: float) -> bytes:
    return json.dumps({'type': 'odom', 'pv': PROTO_VERSION, 't_ns': int(t_ns),
                       'x': float(x), 'y': float(y), 'yaw': float(yaw),
                       'v': float(v), 'wz': float(wz)},
                      separators=(',', ':')).encode('utf-8')


def decode(data: bytes):
    """-> dict, 不認得就回 None (別的程式剛好送到這個 port 時不要當掉)。"""
    try:
        m = json.loads(data.decode('utf-8'))
    except (UnicodeDecodeError, ValueError):
        return None
    if not isinstance(m, dict) or m.get('type') not in ('det', 'odom'):
        return None
    return m


def parse_hostport(s: str, default_port: int):
    if not s:
        return None
    if ':' in s:
        h, p = s.rsplit(':', 1)
        return h, int(p)
    return s, int(default_port)
