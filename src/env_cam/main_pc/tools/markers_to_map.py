#!/usr/bin/env python3
"""把「捲尺量的標記點座標」轉到 LiDAR 地圖 (map) 座標 -> markers_map.csv (外參校正用的世界座標)。

    python3 tools/markers_to_map.py --tape car_run_data/env_cam/markers_tape.csv --car car_run_data/env_cam/markers_car.csv \\
        -o car_run_data/env_cam/markers_map.csv

為什麼要這一步: 融合、Nav2、MPC 用的世界座標是 LiDAR 地圖的 map 座標 (slam_toolbox 開始建圖
那一刻的車子位姿), 不是你在地上拉捲尺定的座標。相機的外參必須跟地圖同一個座標系, 不然相機
與 LiDAR 會各說各話 (融合會把兩個都擋掉)。

    --tape  每個標記點在「捲尺座標」(自己定的原點與 x 軸) 的位置, 全部的點
    --car   車停在其中幾個點上時 LiDAR 定位量到的位置 (ros2 run env_cam_car env_cam_capture_pose)
            至少 2 點, 建議 4 點以上、分散在場地的四個角

用 --car 的點算一個剛體轉換 (旋轉 + 平移, 最小平方), 套到 --tape 的所有點。只給 --car 不給 --tape
時, 直接把那些點當成標記點 (每個標記點都要停過車)。

印出來要看的:
  * 殘差: 每個配對點轉過去之後差多少。> 2 cm 通常是那一點車沒停好或捲尺量錯
  * 尺度: 如果允許縮放, 最佳的比例是多少。偏離 1 超過 0.3% (10 m 差 3 cm) = 捲尺量的有系統誤差
  * 車頭方向: 車停的時候車頭朝捲尺的 +x, 所以 (LiDAR 量到的 yaw - 旋轉角) 應該每一點都差不多
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from markers_io import read_markers, write_markers  # noqa: E402


def read_car_csv(path):
    out = {}
    with open(path, encoding='utf-8') as f:
        for r in csv.DictReader(line for line in f if not line.lstrip().startswith('#')):
            out[r['id'].strip()] = (float(r['x']), float(r['y']), float(r.get('yaw_deg') or 0.0))
    return out


def fit_rigid_2d(A, B, scale=False):
    """B ≈ s R A + t (最小平方, Umeyama)。-> (R 2x2, t 2, s)"""
    A, B = np.asarray(A, float), np.asarray(B, float)
    ma, mb = A.mean(0), B.mean(0)
    A0, B0 = A - ma, B - mb
    U, S, Vt = np.linalg.svd(B0.T @ A0)
    D = np.diag([1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = float((S * np.diag(D)).sum() / (A0 ** 2).sum()) if scale else 1.0
    t = mb - s * R @ ma
    return R, t, s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tape', default='', help='捲尺座標的標記點 CSV (id,x,y[,z])')
    ap.add_argument('--car', required=True, help='env_cam_capture_pose 的輸出')
    ap.add_argument('-o', '--out', required=True)
    a = ap.parse_args(argv)

    car = read_car_csv(a.car)
    if not a.tape:
        out = {k: [v[0], v[1], 0.0] for k, v in car.items()}
        write_markers(a.out, out, comment=f'由 {os.path.basename(a.car)} 直接產生 (車停在每一個點上量的)')
        print(f'{len(out)} 個標記點 -> {a.out}')
        return 0

    tape = read_markers(a.tape)
    common = [k for k in car if k in tape]
    missing = [k for k in car if k not in tape]
    if missing:
        print(f'!! {a.car} 裡這些編號不在 {a.tape}: {missing}')
    if len(common) < 2:
        print(f'配對的點只有 {len(common)} 個, 至少要 2 個 (建議 4 個以上、分散在四個角)')
        return 1
    A = np.array([tape[k][:2] for k in common])
    B = np.array([car[k][:2] for k in common])
    R, t, _ = fit_rigid_2d(A, B)
    _, _, s = fit_rigid_2d(A, B, scale=True)
    th = math.atan2(R[1, 0], R[0, 0])
    res = B - (A @ R.T + t)
    e = np.linalg.norm(res, axis=1)
    print(f'捲尺座標 -> 地圖: 旋轉 {math.degrees(th):+.3f}°, 平移 ({t[0]:+.4f}, {t[1]:+.4f}) m, '
          f'{len(common)} 個配對點')
    print('  點    殘差 (mm)   車頭 - 旋轉 (°)')
    for k, r_, ei in zip(common, res, e):
        hd = (car[k][2] - math.degrees(th) + 180) % 360 - 180
        flag = '  <- 偏大' if ei > 0.02 else ''
        print(f'  {k:>4}  {ei * 1e3:7.1f} ({r_[0] * 1e3:+.0f}, {r_[1] * 1e3:+.0f})   {hd:+7.2f}{flag}')
    span = float(np.ptp(A, axis=0).max())
    print(f'  殘差 RMS {np.sqrt(np.mean(e ** 2)) * 1e3:.1f} mm, 最大 {e.max() * 1e3:.1f} mm; '
          f'允許縮放時最佳比例 {s:.5f} ({(s - 1) * 100:+.2f}%, 配對點最遠相距 {span:.1f} m)')
    if len(common) == 2:
        print('  !! 只有 2 點: 殘差一定是 0, 看不出誤差 —— 多停幾點')
    if abs(s - 1) > 0.003 and len(common) >= 3:
        print('  !! 比例偏離 1 超過 0.3%: 捲尺座標可能有系統誤差 (量的時候沒拉直? 單位?)')

    out = {}
    for k, (x, y, z) in tape.items():
        p = R @ np.array([x, y]) + t
        out[k] = [float(p[0]), float(p[1]), float(z)]
    write_markers(a.out, out, comment=(
        f'由 {os.path.basename(a.tape)} 轉到地圖座標 (map)。旋轉 {math.degrees(th):+.4f} 度, '
        f'平移 ({t[0]:+.4f}, {t[1]:+.4f}) m, 配對點殘差 RMS {np.sqrt(np.mean(e ** 2)) * 1e3:.1f} mm\n'
        f'配對點: {", ".join(common)}'))
    print(f'{len(out)} 個標記點 (地圖座標) -> {a.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
