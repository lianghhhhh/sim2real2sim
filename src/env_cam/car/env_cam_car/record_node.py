#!/usr/bin/env python3
"""【車上】錄「參考位姿 + 車框 + 融合輸出」成 jsonl。格式跟 car_loc_multicam/scripts/record_bbox.py 一樣,
所以 car_loc_multicam/scripts/fit_car_model.py 直接吃得下; tools/autolabel.py 也用它。

    {"k": "gt",   "t": 曝光/量測時刻, "x":, "y":, "yaw":}     <- --ref  (實體車沒有真值: 用 LiDAR)
    {"k": "est",  "t":, "x":, "y":, "yaw":}                  <- --est  (要比較的那條, 可省略)
    {"k": "bbox", "t":, "cam": "env_cam_0", "boxes": [[u1, v1, u2, v2, conf], ...]}

    ros2 run env_cam_car env_cam_record --out /s2r/car_run_data/rec_lidar.jsonl \\
        --ref /fusion_loc/odom --dur 600
    (ref 用「multicam:=false 的融合」= LiDAR + IMU + 輪速, 不含相機, 才不會自己驗自己)

Ctrl-C 或 --dur 秒 (牆上時鐘) 到了就結束。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PolygonStamped
from nav_msgs.msg import Odometry


def st(s):
    return s.sec + s.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ros_args = []
    if '--ros-args' in argv:
        i = argv.index('--ros-args')
        argv, ros_args = argv[:i], argv[i:]
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--out', required=True)
    ap.add_argument('--ref', default='/fusion_loc/odom', help='參考位姿 (記成 k=gt)')
    ap.add_argument('--est', default='', help='要比較的估計 (記成 k=est), 空 = 不錄')
    ap.add_argument('--cams', type=int, default=8, help='錄 /env_cam_0..N-1/car_bbox')
    ap.add_argument('--cam-names', default='', help='逗號分隔, 給了就取代 --cams')
    ap.add_argument('--dur', type=float, default=0.0, help='秒; 0 = 直到 Ctrl-C')
    a = ap.parse_args(argv)

    rclpy.init(args=['--ros-args'] + ros_args[1:] if ros_args else None)
    node = rclpy.create_node('env_cam_record')
    out = open(a.out, 'w', encoding='utf-8')
    n = {'gt': 0, 'est': 0, 'bbox': 0}

    def od(m, k):
        p = m.pose.pose.position
        out.write(json.dumps(dict(k=k, t=st(m.header.stamp), x=p.x, y=p.y,
                                  yaw=yaw_of(m.pose.pose.orientation),
                                  v=m.twist.twist.linear.x, wz=m.twist.twist.angular.z)) + '\n')
        n[k] += 1

    def bb(m):
        pts = m.polygon.points
        out.write(json.dumps(dict(
            k='bbox', t=st(m.header.stamp), cam=m.header.frame_id,
            boxes=[[pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y, pts[i].z]
                   for i in range(0, len(pts) - 1, 2)])) + '\n')
        n['bbox'] += 1

    node.create_subscription(Odometry, a.ref, lambda m: od(m, 'gt'), 50)
    if a.est:
        node.create_subscription(Odometry, a.est, lambda m: od(m, 'est'), 50)
    names = [s for s in a.cam_names.split(',') if s] or [f'env_cam_{i}' for i in range(a.cams)]
    for nm in names:
        node.create_subscription(PolygonStamped, f'/{nm}/car_bbox', bb, 50)
    node.get_logger().info(f'錄 {a.ref} (gt)' + (f' + {a.est} (est)' if a.est else '')
                           + f' + {len(names)} 台相機的框 -> {a.out}')
    t0 = last = time.time()
    try:
        while rclpy.ok() and (a.dur <= 0 or time.time() - t0 < a.dur):
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.time() - last > 10:
                last = time.time()
                node.get_logger().info(f'{time.time() - t0:.0f} s: gt {n["gt"]} / est {n["est"]} '
                                       f'/ bbox {n["bbox"]}')
                out.flush()
    except KeyboardInterrupt:
        pass
    finally:
        out.close()
        print(f'寫好 {a.out}: gt {n["gt"]} / est {n["est"]} / bbox {n["bbox"]}', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
