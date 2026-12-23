#!/usr/bin/env python3
"""【車上】車停在地上的標記點上, 量它在地圖 (map) 裡的位置。互動式, 一次一個點。

    ros2 run env_cam_car env_cam_capture_pose --out /s2r/car_run_data/markers_car.csv
    (定位要先開著: collect_all 實體車參數 + multicam:=false, 也就是 LiDAR + IMU + 輪速的融合)

每一個點: 把車擺好 (標記點在四個輪子著地點的正中間, 車頭朝標記座標系的 +x) ->
輸入標記點編號 -> 它收 --sec 秒的位姿取平均, 檢查車真的停著 -> 寫一列:

    id,x,y,yaw_deg,n,std_mm
    3,1.2034,-0.4987,90.12,60,0.8

tools/markers_to_map.py 拿這個檔案跟捲尺量的標記座標配對, 算出「捲尺座標 -> 地圖」的轉換。
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time

import rclpy
from nav_msgs.msg import Odometry


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--out', required=True)
    ap.add_argument('--topic', default='/fusion_loc/odom')
    ap.add_argument('--sec', type=float, default=3.0)
    # 每一則位姿的抖動 (不是平均值的誤差; 平均值的誤差 = 抖動 / sqrt(則數))。
    # /lidar_loc/odom (只有雷射) 靜止時單幀抖動約 6 mm (2026-12-21 a395 實測), 5 mm 會一直擋
    ap.add_argument('--max-std-mm', type=float, default=10.0)
    a = ap.parse_args(argv)

    rclpy.init()
    node = rclpy.create_node('env_cam_capture_pose')
    buf = []
    lock = threading.Lock()

    def cb(m):
        p = m.pose.pose.position
        with lock:
            buf.append((p.x, p.y, yaw_of(m.pose.pose.orientation)))
    node.create_subscription(Odometry, a.topic, cb, 50)
    th = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    th.start()

    new = not os.path.exists(a.out)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    f = open(a.out, 'a', encoding='utf-8')
    if new:
        f.write('id,x,y,yaw_deg,n,std_mm\n')
    print(f'訂閱 {a.topic}, 寫到 {a.out}。輸入標記點編號後按 Enter (空白 = 結束)。', flush=True)
    try:
        while True:
            s = input('標記點編號> ').strip()
            if not s:
                break
            with lock:
                buf.clear()
            time.sleep(a.sec)
            with lock:
                d = list(buf)
            if len(d) < 5:
                print(f'  只收到 {len(d)} 則 —— {a.topic} 有在發嗎?')
                continue
            xs = [v[0] for v in d]
            ys = [v[1] for v in d]
            c = sum(math.cos(v[2]) for v in d)
            sn = sum(math.sin(v[2]) for v in d)
            mx, my, myaw = sum(xs) / len(d), sum(ys) / len(d), math.atan2(sn, c)
            std = math.sqrt(sum((x - mx) ** 2 + (y - my) ** 2 for x, y in zip(xs, ys)) / len(d))
            print(f'  {s}: x {mx:.4f}  y {my:.4f}  yaw {math.degrees(myaw):.2f}°  '
                  f'({len(d)} 則, 抖動 {std * 1e3:.1f} mm)')
            if std * 1e3 > a.max_std_mm:
                print('  抖動太大 (車在動? 定位不穩?), 沒有寫入, 再量一次')
                continue
            f.write(f'{s},{mx:.4f},{my:.4f},{math.degrees(myaw):.2f},{len(d)},{std * 1e3:.1f}\n')
            f.flush()
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        f.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
