#!/usr/bin/env python3
"""量 Isaac 現在跑幾倍速 (real-time factor): 比較 /clock 的模擬時間與牆上時間。

Isaac 比真實時間慢時, 用牆上時間計時的東西 (ros2 topic pub -t、固定頻率的 teleop / 控制器)
在模擬裡跑的時間會變短; 用 /clock 計時的 (measure_turn.py record --sim、actuator_model) 不受影響。

    python3 scripts/check_rtf.py            # 量 8 秒 (Isaac 要在 Play)
    python3 scripts/check_rtf.py --secs 15
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock

ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
ap.add_argument('--secs', type=float, default=8.0)
a = ap.parse_args()

rclpy.init()
node = Node('check_rtf')
samples = []
node.create_subscription(Clock, '/clock',
                         lambda m: samples.append((time.time(), m.clock.sec + m.clock.nanosec * 1e-9)), 10)
t0 = time.time()
while time.time() - t0 < a.secs:
    rclpy.spin_once(node, timeout_sec=0.05)
if len(samples) < 10:
    print(f'/clock 只收到 {len(samples)} 筆: Isaac 沒在 Play, 或 ROS_DOMAIN_ID 不對')
else:
    (w0, c0), (w1, c1) = samples[len(samples) // 10], samples[-1]      # 丟掉開頭 (DDS 連線)
    rtf = (c1 - c0) / (w1 - w0)
    print(f'牆上 {w1 - w0:.2f} s, 模擬 {c1 - c0:.2f} s -> {rtf:.2f} 倍速 '
          f'(/clock {len(samples) / (time.time() - t0):.0f} 筆/s)')
    print(f'ros2 topic pub 跑 6 s (牆上) = 模擬裡 {6 * rtf:.1f} s')
node.destroy_node()
rclpy.shutdown()
