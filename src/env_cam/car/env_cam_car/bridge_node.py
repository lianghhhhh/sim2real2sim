#!/usr/bin/env python3
"""【車上】轉接節點 (跑在融合的那台): 樹莓派的 UDP 框 <-> ROS。

    UDP :47800  {"type":"det", "cam":"env_cam_3", ...}  ─>  /env_cam_3/car_bbox (PolygonStamped)
    /fusion_loc/odom (20 Hz)  ─>  UDP 回送給每一台送過框的樹莓派 (送框的那個位址, ROI 用)

/env_cam_i/car_bbox 的格式跟 car_loc_multicam 的 bbox_msg.py 一樣, header.stamp = 樹莓派
蓋的曝光時刻, 所以融合節點 (collect_all / fusion_loc / sensor_mpc 給 `detector:=false`)
完全不知道框是從樹莓派來的。

status (每 5 s) 印一行結論 + 每台一行的表: 每秒收到幾則、看到車的比例、**延遲**
(收到時這台的時鐘 - 樹莓派蓋的曝光時刻)、YOLO 推論時間、看整張還是 ROI。
延遲就是「樹莓派的時鐘跟這台對得上嗎」的檢查: 正常是 50~200 ms (推論 + 網路);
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


def _w(text):
    """終端機上的顯示寬度 (中文字佔 2 格)"""
    import unicodedata
    return sum(2 if unicodedata.east_asian_width(c) in 'WF' else 1 for c in text)


def _pad(text, n):
    return text + ' ' * max(0, n - _w(text))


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
            sts = set()
            for c in cfg.get('cameras', []):
                if c.get('enabled', True):
                    self.topics[c['name']] = c.get('detection_topic') or f"/{c['name']}/car_bbox"
                    st = str((c.get('calib') or {}).get('status') or '')
                    if st.startswith('template'):
                        templ.append(c['name'])
                        sts.add(st)
            if templ:
                why = ('外參是校正座標 (骨架區中心), 還沒換到 LiDAR 地圖座標'
                       if sts == {'template_world_frame'} else '位置是 Isaac 抄來的')
                self.get_logger().warn(
                    f'外參還不能用在融合: {" ".join(templ)} (calib.status = {"/".join(sorted(sts))}, {why})。'
                    '收框、對時檢查照常; 但融合用這些相機算出來的位置會是錯的, 樹莓派也不會做 ROI (只看整張)。'
                    '修正: calib_import.py --world .. --car .. --write -> pis.sh deploy + car-sync')
        self.templ = templ if cf else []
        self.only_known = bool(self.topics)
        self.pubs = {}
        self.stats = {}
        self.lock = threading.Lock()
        self.odom_period = 1.0 / float(g('odom_rate')) if float(g('odom_rate')) > 0 else 0.0
        self.last_odom_tx = 0.0
        self.odom_n = 0                      # 這個 status 週期收到幾則融合位置
        self.odom_last = -1e9
        self.odom_topic = g('odom_topic')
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
            f'收框: UDP :{g("det_port")} -> /env_cam_i/car_bbox'
            + (f' (只收 {" ".join(self.topics)})' if self.only_known else ' (任何名字)')
            + f' | 回送: {g("odom_topic")} -> 樹莓派 (ROI 用) @ {g("odom_rate"):g} Hz\n'
            f'每 {g("status_period"):g} 秒印一張表。欄位: 收到 = 每秒收到幾張 (= 樹莓派的 fps) | '
            '看到車 = 有框的比例 (車不在那台畫面裡時 0% 是正常的) | '
            '延遲 = 拍照那一刻到這台收到 (正常 50-200 ms; 負的或 > 500 ms = 對時壞了) | '
            'YOLO = 推論時間 | 看哪裡 = 整張 / ROI (只看車附近; 要外參 + 融合位置)')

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
        self.odom_n += 1
        self.odom_last = now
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
        per = float(self.get_parameter('status_period').value)
        rows, bad, seen, ages_all, n_ok = [], [], [], [], 0
        with self.lock:
            for name, s in sorted(self.stats.items()):
                if s.addr is None:
                    rows.append(('✘', name, '沒收到過 (樹莓派有 start 嗎? BRIDGE IP 對嗎?)'))
                    bad.append(f'{name} 沒收到')
                    continue
                if now - s.last_rx > 2.0:
                    rows.append(('✘', name, f'斷線 {now - s.last_rx:.0f} 秒 (樹莓派停了 / 網路斷了)'))
                    bad.append(f'{name} 斷線')
                    continue
                age = sorted(s.ages)[len(s.ages) // 2] if s.ages else float('nan')
                det = 100.0 * s.n_det / max(s.n, 1)
                n_roi, n_full = s.modes.get('roi', 0), s.modes.get('full', 0)
                where = ('整張' if n_roi == 0 else 'ROI' if n_full == 0
                         else f'ROI {100 * n_roi // (n_roi + n_full)}%')
                ok = not (s.ages and (age < -0.02 or age > 0.5))
                if not ok:
                    bad.append(f'{name} 延遲 {age * 1e3:.0f} ms')
                else:
                    n_ok += 1
                if det >= 50:
                    seen.append(name)
                if s.ages:
                    ages_all.append(age)
                if s.lost:
                    where += f'  (掉 {s.lost} 張)'
                rows.append(('✔' if ok else '✘', name, f'{s.n / per:.0f}/s', f'{det:.0f}%',
                             f'{age * 1e3:.0f} ms', f'{s.infer:.0f} ms', where))
                s.n = s.n_det = s.lost = 0
                s.ages = []
                s.modes = {}
            n_odom, self.odom_n = self.odom_n, 0
            n_peers = sum(1 for s in self.stats.values() if s.addr and now - s.last_rx < self.peer_timeout)
        if not rows:
            self.get_logger().info('還沒有任何樹莓派送框過來 (檢查 pis.conf 的 BRIDGE、防火牆、樹莓派有沒有 start detect)')
            return

        n_all = len(rows)
        head = [f'{n_ok}/{n_all} 台正常']
        if ages_all:
            lo, hi = round(min(ages_all) * 1e3), round(max(ages_all) * 1e3)
            head.append(f'延遲 {lo} ms' if lo == hi else f'延遲 {lo}~{hi} ms')
        head.append('看到車: ' + (' '.join(seen) if seen else '沒有'))
        if now - self.odom_last < 2.0:
            head.append(f'融合位置 {n_odom / per:.0f} Hz -> 回送 {n_peers} 台')
        else:
            head.append(f'沒收到融合位置 ({self.odom_topic}; 融合沒開時正常) -> 樹莓派只看整張')
        if self.templ:
            head.append('外參未校正')

        hdr = ('', '相機', '收到', '看到車', '延遲', 'YOLO', '看哪裡')
        w = [max(_w(r[i]) for r in rows + [hdr] if len(r) == len(hdr)) for i in range(len(hdr))]
        lines = []
        for r in [hdr] + rows:
            if len(r) == 3:                       # 沒收到 / 斷線: 一句話
                lines.append(f'  {_pad(r[0], w[0])}  {_pad(r[1], w[1])}  {r[2]}')
            else:
                lines.append('  ' + '  '.join(_pad(c, w[i]) for i, c in enumerate(r)).rstrip())
        text = ('✔ ' if not bad else '✘ ') + ' | '.join(head) + '\n' + '\n'.join(lines)
        if bad:
            text += ('\n  問題: ' + ', '.join(bad)
                     + '\n  延遲正常是 50-200 ms; 負的 = 樹莓派的時鐘比這台快; > 500 ms 融合的倒帶補不回來 '
                     '-> 主電腦跑 pis.sh sync 看對時')
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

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
        # 關閉時可能收到第二個 SIGINT (終端機 Ctrl-C + ros2 launch 轉發), 收尾時不要再印 traceback
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
