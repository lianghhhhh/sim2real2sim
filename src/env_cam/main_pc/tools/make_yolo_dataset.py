#!/usr/bin/env python3
"""把標好的整張照片做成 YOLO 訓練集 —— **用跟執行時一模一樣的 ROI 縮放**。

    python3 tools/make_yolo_dataset.py car_run_data/env_cam/autolabel [其他標好的資料夾 ...] --out car_run_data/env_cam/yolo_ds
    yolo detect train model=yolo26n.pt data=car_run_data/env_cam/yolo_ds/data.yaml imgsz=320 epochs=150 ...
    yolo export model=.../best.pt format=onnx imgsz=320 end2end=False

為什麼: 執行時 YOLO 看到的是 roi.make_canvas() 的畫布 —— 以預測框為中心、邊長 roi-scale 倍框大小的
視窗, 縮進 imgsz x imgsz (見 car_loc_multicam/detector_node.py 的說明: Isaac 上裁小塊放大反而
8 台全認不得)。所以訓練資料也要是那個樣子:

**預設值 = 實體車的執行參數** (pis.conf 的 PI_EXTRA_ARGS: --roi-scale 8 --roi-min 320, 模型 320):
實體車在原圖約 92x73 px, 畫布裡約 40 px。改了 pis.conf 的 ROI 參數或模型大小, 這裡也要給一樣的值。
Isaac 的車與模型是 --imgsz 512 --roi-scale 18 --roi-min 512 (車約 28 px)。

  * 每張有車的照片 -> --canvases 張畫布: 視窗大小 x [1/(1+j), 1+j] 隨機、中心偏 ±--jitter 倍邊長
    (模擬預測不準), 放置規則跟執行時一樣 (roi.roi_window)
  * 再放 --full 張整張的 (預測還沒有時跑整張, ultralytics 會自己縮到 512)
  * 沒有車的照片 -> 隨機位置的畫布, 空 label (學「沒有車」)
驗證集照時間切 (每台相機每 --block 秒一塊整塊分), 不會有「同一秒的鄰居」一個在 train 一個在 val。

輸入資料夾要有 images/ 與 labels/ (autolabel.py 的輸出, 或任何 YOLO 格式的標注)。
"""
from __future__ import annotations

import argparse
import hashlib
import math
import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import envcam_yaml  # noqa: E402

envcam_yaml.ensure_import_path()


def read_label(path, W, H):
    boxes = []
    if os.path.exists(path):
        with open(path) as f:
            for line in f:
                p = line.split()
                if len(p) >= 5:
                    c, cx, cy, w, h = int(p[0]), *map(float, p[1:5])
                    boxes.append((c, (cx - w / 2) * W, (cy - h / 2) * H, (cx + w / 2) * W, (cy + h / 2) * H))
    return boxes


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('inputs', nargs='+')
    ap.add_argument('--out', required=True)
    ap.add_argument('--imgsz', type=int, default=320, help='畫布大小 = 模型輸入 (實體 320; Isaac 512)')
    ap.add_argument('--roi-scale', type=float, default=8.0, help='跟 pis.conf 的 --roi-scale 一樣 (Isaac 18)')
    ap.add_argument('--roi-min', type=int, default=320, help='跟 pis.conf 的 --roi-min 一樣 (Isaac 512)')
    ap.add_argument('--canvases', type=int, default=3)
    ap.add_argument('--full', type=int, default=1)
    ap.add_argument('--neg-canvases', type=int, default=1)
    ap.add_argument('--jitter', type=float, default=0.15, help='視窗中心偏移 (倍邊長)')
    ap.add_argument('--scale-jitter', type=float, default=0.25, help='視窗大小倍率的範圍 1±')
    ap.add_argument('--min-visible', type=float, default=0.5)
    ap.add_argument('--val-frac', type=float, default=0.15)
    ap.add_argument('--block', type=float, default=30.0)
    ap.add_argument('--seed', type=int, default=0)
    return ap


def main(argv=None):
    a = build_parser().parse_args(argv)
    import cv2
    from env_cam_pi.roi import make_canvas, roi_window
    from env_cam_pi.sources import parse_frame_name

    rnd = random.Random(a.seed)
    for sp in ('train', 'val'):
        for sub in ('images', 'labels'):
            os.makedirs(os.path.join(a.out, sp, sub), exist_ok=True)
    stats = dict(train=0, val=0, pos_canvas=0, neg_canvas=0, full=0, dropped=0)
    sizes = []

    def split_of(stem):
        cam, t_ns = parse_frame_name(stem + '.jpg')
        key = f'{cam}_{int(t_ns * 1e-9 // a.block)}' if t_ns else stem
        h = int(hashlib.md5(key.encode()).hexdigest()[:8], 16) / 0xFFFFFFFF
        return 'val' if h < a.val_frac else 'train'

    def put(sp, name, img, boxes):
        n = img.shape
        cv2.imwrite(os.path.join(a.out, sp, 'images', name + '.jpg'), img,
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
        with open(os.path.join(a.out, sp, 'labels', name + '.txt'), 'w') as f:
            for c, x1, y1, x2, y2 in boxes:
                f.write(f'{c} {(x1 + x2) / 2 / n[1]:.6f} {(y1 + y2) / 2 / n[0]:.6f} '
                        f'{(x2 - x1) / n[1]:.6f} {(y2 - y1) / n[0]:.6f}\n')
        stats[sp] += 1

    for d in a.inputs:
        imdir = os.path.join(d, 'images')
        for fn in sorted(os.listdir(imdir)):
            stem, ext = os.path.splitext(fn)
            if ext.lower() not in ('.jpg', '.jpeg', '.png'):
                continue
            img = cv2.imread(os.path.join(imdir, fn))
            if img is None:
                continue
            H, W = img.shape[:2]
            boxes = read_label(os.path.join(d, 'labels', stem + '.txt'), W, H)
            sp = split_of(stem)
            for i in range(a.full):
                put(sp, f'{stem}_full{i}', img, boxes)
                stats['full'] += 1
            if boxes:
                c0, x1, y1, x2, y2 = boxes[0]
                bw, bh = x2 - x1, y2 - y1
                for i in range(a.canvases):
                    sc = a.roi_scale * math.exp(rnd.uniform(-1, 1) * math.log(1 + a.scale_jitter))
                    side_guess = max(max(bw, bh) * sc, a.roi_min)
                    dx, dy = (rnd.uniform(-a.jitter, a.jitter) * side_guess for _ in range(2))
                    pred = np.array([x1 + dx, y1 + dy, x2 + dx, y2 + dy])
                    roi = roi_window(pred, W, H, sc, a.roi_min)
                    if roi is None:
                        continue
                    can, k, ox, oy = make_canvas(img, roi, a.imgsz)
                    if can is None:
                        continue
                    out = []
                    ok = True
                    for c, u1, v1, u2, v2 in boxes:
                        q = [(u1 - ox) * k, (v1 - oy) * k, (u2 - ox) * k, (v2 - oy) * k]
                        area = (q[2] - q[0]) * (q[3] - q[1])
                        cq = [max(q[0], 0), max(q[1], 0), min(q[2], a.imgsz), min(q[3], a.imgsz)]
                        carea = max(cq[2] - cq[0], 0) * max(cq[3] - cq[1], 0)
                        if area <= 0 or carea <= 0:
                            continue
                        if carea / area < a.min_visible:
                            ok = False
                            break
                        out.append((c, *cq))
                        sizes.append(max(cq[2] - cq[0], cq[3] - cq[1]))
                    if not ok:
                        stats['dropped'] += 1
                        continue
                    put(sp, f'{stem}_roi{i}', can, out)
                    stats['pos_canvas'] += 1
            else:
                for i in range(a.neg_canvases):
                    side = int(rnd.uniform(a.roi_min, 2.2 * a.roi_min))
                    x0 = rnd.randint(-side // 4, max(W - 3 * side // 4, -side // 4))
                    y0 = rnd.randint(-side // 4, max(H - 3 * side // 4, -side // 4))
                    can, *_ = make_canvas(img, (x0, y0, side), a.imgsz)
                    if can is not None:
                        put(sp, f'{stem}_neg{i}', can, [])
                        stats['neg_canvas'] += 1

    with open(os.path.join(a.out, 'data.yaml'), 'w', encoding='utf-8') as f:
        f.write(f'path: {os.path.abspath(a.out)}\ntrain: train/images\nval: val/images\n'
                'names:\n  0: small_car\n')
    med = float(np.median(sizes)) if sizes else float('nan')
    print(f'train {stats["train"]} / val {stats["val"]} 張 (ROI 畫布 {stats["pos_canvas"]}, '
          f'負樣本畫布 {stats["neg_canvas"]}, 整張 {stats["full"]}, 車被切掉太多丟掉 {stats["dropped"]})')
    print(f'畫布裡車的大小中位數 {med:.0f} px (執行時約 {a.imgsz / a.roi_scale:.0f} px)')
    print(f'-> {a.out}/data.yaml')
    return 0


if __name__ == '__main__':
    sys.exit(main())
