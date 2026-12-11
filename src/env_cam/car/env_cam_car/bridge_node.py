#!/usr/bin/env python3
"""【車上】轉接節點 (跑在融合的那台): 樹莓派的 UDP 框 <-> ROS。

    UDP :47800  {"type":"det", "cam":"env_cam_3", ...}  ─>  /env_cam_3/car_bbox (PolygonStamped)
    /fusion_loc/odom (20 Hz)  ─>  UDP 回送給每一台送過框的樹莓派 (送框的那個位址, ROI 用)

/env_cam_i/car_bbox 的格式跟 car_loc_multicam 的 bbox_msg.py 一樣, header.stamp = 樹莓派
蓋的曝光時刻, 所以融合節點 (collect_all / fusion_loc / sensor_mpc 給 `detector:=false`)
完全不知道框是從樹莓派來的。

status (每 5 s) 印每台: 每秒幾則、偵測率、**年齡** (收到時的時鐘 - 曝光時刻) 與推論時間。
年齡就是「樹莓派的時鐘跟這台對得上嗎」的檢查: 正常是 50~200 ms (推論 + 網路);
負的或 > 0.5 s 都代表對時壞了 —— 融合的倒帶只補 rewind_horizon (0.4 s) 以內的延遲。

    ros2 run env_cam_car env_cam_bridge
    ros2 launch env_cam_car bridge.launch.py
"""
from __future__ import annotations

import math
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import Point32, PolygonStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .udp_protocol import DET_PORT, decode, encode_odom, split_ns


class CamStat:
    __slots__ = ('n', 'n_det', 'ages', 'infer', 'addr', 'host', 'last_rx', 'seq', 'lost', 'modes')

    def __init__(self):
        self.n = self.n_det = self.lost = 0
        self.ages = []
        self.infer = 0.0
        self.addr = None
        self.host = ''
        self.last_rx = 0.0
        self.seq = None
        self.modes = {}


class EnvCamBridge(Node):

    def __init__(self):
        super().__init__('env_cam_bridge')
        p = self.declare_parameter
        p('det_port', DET_PORT)
        p('odom_topic', '/fusion_loc/odom')
        p('odom_rate', 20.0)                 # 回送位置的頻率 (Hz); ROI 只要大概的位置
        p('cameras_file', '')                # 有給就用裡面的 detection_topic, 並只收這些名字
        p('status_period', 5.0)
        p('peer_timeout', 5.0)               # 這麼久沒收到框就不再回送位置給那台
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.topics = {}
        cf = g('cameras_file')
        if cf:
            import yaml
            with open(cf, encoding='utf-8') as f:
                cfg = yaml.safe_load(f)
            templ = []
            for c in cfg.get('cameras', []):
                if c.get('enabled', True):
                    self.topics[c['name']] = c.get('detection_topic') or f"/{c['name']}/car_bbox"
                    if str((c.get('calib') or {}).get('status') or '').startswith('template'):
                        templ.append(c['name'])
            if templ:
                self.get_logger().warn(
                    f'{", ".join(templ)} 還沒校正 (calib.status template_from_isaac): 外參是 Isaac 抄來的, '
                    '融合用它們的框算出來的位置會是錯的 —— 先跑 calib_intrinsics / calib_extrinsics')
        self.only_known = bool(self.topics)
        self.pubs = {}
        self.stats = {}
        self.lock = threading.Lock()
        self.odom_period = 1.0 / float(g('odom_rate')) if float(g('odom_rate')) > 0 else 0.0
        self.last_odom_tx = 0.0
        self.peer_timeout = float(g('peer_timeout'))
        self.unknown = set()

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind(('0.0.0.0', int(g('det_port'))))
        self.sock.settimeout(0.5)

        for name in self.topics:
            self._pub(name)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 20)
        self.create_timer(float(g('status_period')), self.status)
        self.running = True
        self.th = threading.Thread(target=self._rx_loop, daemon=True)
        self.th.start()
        self.get_logger().info(
            f'UDP :{g("det_port")} -> /env_cam_i/car_bbox'
            + (f' (只收 {", ".join(self.topics)})' if self.only_known else ' (任何名字)')
            + f' | {g("odom_topic")} -> 樹莓派 (回送到送框的位址) @ {g("odom_rate")} Hz')

    def _pub(self, name):
        if name not in self.pubs:
            topic = self.topics.get(name, f'/{name}/car_bbox')
            self.pubs[name] = self.create_publisher(PolygonStamped, topic, 10)
            self.stats.setdefault(name, CamStat())
        return self.pubs[name]

    # ------------------------------------------------------------------ 收框
    def _rx_loop(self):
        while self.running and rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            m = decode(data)
            if not m or m['type'] != 'det':
                continue
            name = str(m.get('cam', ''))
            if self.only_known and name not in self.topics:
                if name not in self.unknown:
                    self.unknown.add(name)
                    self.get_logger().warn(f'{addr[0]} 送來不認得的相機名字 {name!r} (不在 cameras_file)')
                continue
            sec, nsec = split_ns(int(m['t_ns']))
            msg = PolygonStamped()
            msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nsec
            msg.header.frame_id = name
            for b in m.get('boxes', []):
                x1, y1, x2, y2, conf, cls = b
                msg.polygon.points.append(Point32(x=float(x1), y=float(y1), z=float(conf)))
                msg.polygon.points.append(Point32(x=float(x2), y=float(y2), z=float(cls)))
            now = self.get_clock().now().nanoseconds
            with self.lock:
                pub = self._pub(name)
                s = self.stats[name]
                s.n += 1
                s.n_det += int(bool(m.get('boxes')))
                s.ages.append((now - int(m['t_ns'])) * 1e-9)
                s.infer = float(m.get('inf_ms', 0.0))
                # 回送到封包的來源位址: 樹莓派是用收位置的那個 socket 送的 (port = --odom-port)
                s.addr = addr
                s.host = m.get('host', '')
                s.last_rx = time.monotonic()
                mode = m.get('mode', '')
                s.modes[mode] = s.modes.get(mode, 0) + 1
                seq = int(m.get('seq', 0))
                if s.seq is not None and seq > s.seq + 1:
                    s.lost += seq - s.seq - 1
                s.seq = seq
            pub.publish(msg)

    # ------------------------------------------------------------------ 回送位置
    def on_odom(self, m: Odometry):
        now = time.monotonic()
        if now - self.last_odom_tx < self.odom_period:
            return
        self.last_odom_tx = now
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t_ns = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        data = encode_odom(t_ns, m.pose.pose.position.x, m.pose.pose.position.y, yaw,
                           m.twist.twist.linear.x, m.twist.twist.angular.z)
        with self.lock:
            peers = [s.addr for s in self.stats.values()
                     if s.addr and now - s.last_rx < self.peer_timeout]
        for a in peers:
            try:
                self.sock.sendto(data, a)
            except OSError:
                pass

    # ------------------------------------------------------------------ 狀態
    def status(self):
        now = time.monotonic()
        parts, bad = [], []
        with self.lock:
            items = sorted(self.stats.items())
            for name, s in items:
                if s.addr is None:
                    parts.append(f'{name}: 沒收到')
                    continue
                if now - s.last_rx > 2.0:
                    parts.append(f'{name}: 斷線 {now - s.last_rx:.0f} s')
                    continue
                per = float(self.get_parameter('status_period').value)
                age = sorted(s.ages)[len(s.ages) // 2] if s.ages else float('nan')
                parts.append(f'{name}: {s.n / per:.1f}/s 偵測 {100.0 * s.n_det / max(s.n, 1):.0f}% '
                             f'年齡 {age * 1e3:.0f} ms 推論 {s.infer:.0f} ms'
                             + (f' 掉 {s.lost}' if s.lost else ''))
                if s.ages and (age < -0.02 or age > 0.5):
                    bad.append(f'{name} ({s.host or s.addr[0]}) 年齡 {age * 1e3:.0f} ms')
                s.n = s.n_det = s.lost = 0
                s.ages = []
                s.modes = {}
        if not parts:
            self.get_logger().info('還沒有任何樹莓派送框過來 (檢查 pis.conf 的 BRIDGE、防火牆、樹莓派有沒有 start detect)')
            return
        self.get_logger().info(' | '.join(parts))
        if bad:
            self.get_logger().warn('時鐘可能沒對好: ' + ', '.join(bad)
                                   + ' —— 正常是 50~200 ms; 負的 = 樹莓派的時鐘比這台快; '
                                   '> 0.5 s 融合的倒帶補不回來')

    def destroy_node(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EnvCamBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
