#!/usr/bin/env python3
"""自動標注: 用 LiDAR 定位的位姿 + 相機外參 + 車型, 算出每張錄下來的照片裡車的框 (YOLO 格式)。

    python3 tools/autolabel.py --frames car_run_data/env_cam/records --poses car_run_data/rec_lidar.jsonl \\
        --out car_run_data/env_cam/autolabel

為什麼可以自動標: 外參校好、LiDAR 定位 1~2 cm 準的話, 把車的 3D 外形 (car_model_real.yaml)
投影到畫面上的外接框, 就是「融合節點預期 YOLO 會給的框」—— 用它當標注, 訓練出來的 YOLO
跟車型天生一致 (不會有人工標注「要不要框到夾爪」的習慣差)。2 cm 在 5 m 外約 3 px。
**還是要人看一遍**: review/ 裡的疊圖, 框歪了 (時間沒對齊、定位跳掉、車被人擋住) 的就刪。

輸入:
  --frames  樹莓派錄的 JPEG (pi_main.py --record; 檔名 env_cam_0_<秒>_<奈秒>.jpg = 曝光時刻)
  --poses   車上同時錄的 jsonl (ros2 run env_cam_car env_cam_record, k=gt 那幾列;
            gt 要用**不含相機**的融合 = collect_all 給 multicam:=false)
輸出 (--out):
  images/  labels/ (YOLO: "0 cx cy w h", 正規化)  review/ (每 --review-every 張一張疊圖)
  index.csv (每張的位姿、框、可見比例)
沒有車的照片 (車在畫面外) 留 --neg-keep 比例當負樣本 (空的 label 檔)。
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import random
import shutil
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import envcam_yaml  # noqa: E402

envcam_yaml.ensure_import_path()


def load_poses(path, key='gt'):
    T, X, Y, YAW = [], [], [], []
    with open(path, encoding='utf-8') as f:
        rows = [json.loads(line) for line in f if line.strip()]
    rows = sorted((r for r in rows if r.get('k') == key), key=lambda r: r['t'])
    for r in rows:
        T.append(r['t'])
        X.append(r['x'])
        Y.append(r['y'])
        YAW.append(r['yaw'])
    return np.array(T), np.array(X), np.array(Y), np.unwrap(np.array(YAW))


def interp_pose(poses, t, max_gap):
    T, X, Y, YAW = poses
    i = bisect.bisect_left(T, t)
    if i == 0 or i >= len(T):
        return None
    t0, t1 = T[i - 1], T[i]
    if t - t0 > max_gap or t1 - t > max_gap:
        return None
    w = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
    return (X[i - 1] + w * (X[i] - X[i - 1]), Y[i - 1] + w * (Y[i] - Y[i - 1]),
            YAW[i - 1] + w * (YAW[i] - YAW[i - 1]))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--frames', nargs='+', required=True, help='錄影的資料夾 (可以多個)')
    ap.add_argument('--poses', nargs='+', required=True, help='env_cam_record 的 jsonl (可以多個)')
    ap.add_argument('--pose-key', default='gt')
    ap.add_argument('--cameras', default=envcam_yaml.default_cameras_path())
    ap.add_argument('--car-model', default=os.path.join(os.path.dirname(envcam_yaml.default_cameras_path()),
                                                         'car_model_real.yaml'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--max-gap', type=float, default=0.1, help='照片前後最近的位姿超過這麼久就不標 (s)')
    ap.add_argument('--time-offset', type=float, default=0.0, help='加在照片時戳上 (s), 對時有固定差時用')
    ap.add_argument('--min-visible', type=float, default=0.4, help='框在畫面內的比例低於這個就不用這張')
    ap.add_argument('--neg-keep', type=float, default=0.3, help='沒有車的照片留多少比例當負樣本')
    ap.add_argument('--review-every', type=int, default=20)
    ap.add_argument('--copy', action='store_true', help='複製照片 (預設用 hard link, 不同磁碟才需要)')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args(argv)
    import cv2
    from car_loc_multicam.camera_model import load_cameras
    from car_loc_multicam.car_model import CarModel
    from env_cam_pi.sources import parse_frame_name

    rnd = random.Random(a.seed)
    cams = {c.name: c for c in load_cameras(a.cameras)}
    car = CarModel.from_yaml(a.car_model)
    allp = [load_poses(p, a.pose_key) for p in a.poses]
    T = np.concatenate([p[0] for p in allp])
    order = np.argsort(T)
    poses = tuple(np.concatenate([p[i] for p in allp])[order] for i in range(4))
    poses = (poses[0], poses[1], poses[2], np.unwrap(poses[3]))
    print(f'位姿 {len(T)} 筆, {T.min():.1f} ~ {T.max():.1f} ({T.max() - T.min():.0f} s)')

    files = []
    for d in a.frames:
        for root, _, fs in os.walk(d):
            files += [os.path.join(root, f) for f in fs if f.lower().endswith(('.jpg', '.png'))]
    files.sort()
    for sub in ('images', 'labels', 'review'):
        os.makedirs(os.path.join(a.out, sub), exist_ok=True)
    idx = open(os.path.join(a.out, 'index.csv'), 'w', encoding='utf-8')
    idx.write('file,cam,t,x,y,yaw,u1,v1,u2,v2,visible,label\n')
    n = dict(pos=0, neg=0, no_pose=0, no_cam=0, partial=0, neg_drop=0)
    for f in files:
        cam_name, t_ns = parse_frame_name(f)
        if cam_name not in cams:
            n['no_cam'] += 1
            continue
        t = t_ns * 1e-9 + a.time_offset
        st = interp_pose(poses, t, a.max_gap)
        if st is None:
            n['no_pose'] += 1
            continue
        cam = cams[cam_name]
        box, _ = car.predict_bbox(cam, *st, jac=False)
        W, H = cam.width, cam.height
        label, vis = None, 0.0
        if box is not None:
            u1, v1, u2, v2 = box
            area = max(u2 - u1, 0) * max(v2 - v1, 0)
            cu1, cv1, cu2, cv2_ = max(u1, 0), max(v1, 0), min(u2, W), min(v2, H)
            carea = max(cu2 - cu1, 0) * max(cv2_ - cv1, 0)
            vis = carea / area if area > 0 else 0.0
            if vis >= a.min_visible:
                label = (cu1, cv1, cu2, cv2_)
            elif vis > 0:
                n['partial'] += 1           # 只露一點點: 不當正樣本也不當負樣本
                continue
        else:
            box = (float('nan'),) * 4
        if label is None and rnd.random() > a.neg_keep:
            n['neg_drop'] += 1
            continue
        stem = os.path.splitext(os.path.basename(f))[0]
        ext = os.path.splitext(f)[1]
        dst = os.path.join(a.out, 'images', stem + ext)
        if not os.path.exists(dst):
            if a.copy:
                shutil.copy2(f, dst)
            else:
                try:
                    os.link(f, dst)
                except OSError:
                    shutil.copy2(f, dst)
        with open(os.path.join(a.out, 'labels', stem + '.txt'), 'w') as lf:
            if label is not None:
                u1, v1, u2, v2 = label
                lf.write(f'0 {(u1 + u2) / 2 / W:.6f} {(v1 + v2) / 2 / H:.6f} '
                         f'{(u2 - u1) / W:.6f} {(v2 - v1) / H:.6f}\n')
        n['pos' if label else 'neg'] += 1
        idx.write(f'{os.path.basename(dst)},{cam_name},{t:.6f},{st[0]:.4f},{st[1]:.4f},'
                  f'{math.remainder(st[2], 2 * math.pi):.4f},'
                  + ','.join(f'{v:.1f}' for v in box) + f',{vis:.2f},{int(label is not None)}\n')
        if label is not None and n['pos'] % a.review_every == 1:
            img = cv2.imread(f)
            if img is not None:
                sx, sy = img.shape[1] / W, img.shape[0] / H
                u1, v1, u2, v2 = label
                cv2.rectangle(img, (int(u1 * sx), int(v1 * sy)), (int(u2 * sx), int(v2 * sy)),
                              (0, 255, 0), 2)
                cx, cy = (u1 + u2) / 2 * sx, (v1 + v2) / 2 * sy
                s = max(u2 - u1, v2 - v1) * 4
                crop = img[int(max(cy - s, 0)):int(cy + s), int(max(cx - s, 0)):int(cx + s)]
                if crop.size:
                    cv2.imwrite(os.path.join(a.out, 'review', stem + '.jpg'),
                                cv2.resize(crop, (480, int(480 * crop.shape[0] / max(crop.shape[1], 1)))))
    idx.close()
    print(f'正樣本 {n["pos"]}, 負樣本 {n["neg"]} (丟掉 {n["neg_drop"]} 張沒有車的), '
          f'只露一點點跳過 {n["partial"]}, 沒有位姿 {n["no_pose"]}, 不認得的相機 {n["no_cam"]}')
    if n['no_pose'] > 0.5 * max(len(files), 1):
        print('!! 一半以上的照片找不到位姿: --poses 是同一段時間錄的嗎? 兩邊的時鐘有對好嗎 (照片是 PTP 時間,'
              ' 位姿是車上的時間)?')
    print(f'下一步: 看 {a.out}/review/ —— 框要貼著車; 系統性偏一邊 = 外參或時間差 (--time-offset), '
          f'個別歪掉的到 labels/ 刪掉那張。然後 tools/make_yolo_dataset.py')
    return 0


if __name__ == '__main__':
    sys.exit(main())
