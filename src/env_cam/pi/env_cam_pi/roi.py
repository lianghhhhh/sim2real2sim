#!/usr/bin/env python3
"""一台相機的「預測位置 -> ROI 視窗 -> YOLO -> 框」。不需要 ROS。

**這是 car_loc_multicam/detector_node.py 的 on_image / _detect / _canvas / _predict /
_to_odom_clock 搬出來的版本**, 規則一模一樣 (src/env_cam/test/test_env_cam_real.py 會拿兩邊比);
原本那支節點沒有動。為什麼 ROI 是「把車縮放到固定大小」而不是放大, 見 detector_node.py
的模組說明 —— 簡單說: YOLO 只認得訓練時那個大小的車。

在樹莓派上每台只負責自己那一顆相機, 所以這裡沒有「8 台」的迴圈, 也沒有 max_rate
(幀率由相機設定決定, 見 pi_main.py)。
"""
from __future__ import annotations

import math

import numpy as np

# 跟 detector_node.py 同一組常數
CLOCK_MAX_OFFSET = 1.0
CLOCK_SAMPLES = 15
PAD_VALUE = 114


def roi_window(pred_box_img, W, H, roi_scale, roi_min):
    """預測框 (影像像素) -> ROI 視窗 (x0, y0, side); 預測框完全在畫面外回 None。"""
    b = pred_box_img
    if not (b[2] > 0 and b[3] > 0 and b[0] < W and b[1] < H):
        return None
    side = int(max(max(b[2] - b[0], b[3] - b[1]) * roi_scale, roi_min))
    x0 = int(round(0.5 * (b[0] + b[2]))) - side // 2
    y0 = int(round(0.5 * (b[1] + b[3]))) - side // 2
    # 視窗放得進原圖就推回圖內 (少補灰); 比原圖大就置中, 外面補灰
    if side <= W:
        x0 = min(max(x0, 0), W - side)
    if side <= H:
        y0 = min(max(y0, 0), H - side)
    return (x0, y0, side)


def make_canvas(bgr, roi, n):
    """把視窗縮放 k = n / side 倍貼到灰色畫布上。回傳 (畫布, k, 視窗左上角 x0, y0)。"""
    import cv2
    H, W = bgr.shape[:2]
    x0, y0, side = roi
    k = n / float(side)
    xa, ya, xb, yb = max(x0, 0), max(y0, 0), min(x0 + side, W), min(y0 + side, H)
    if xb <= xa or yb <= ya:
        return None, k, x0, y0
    w = max(1, min(n, int(round((xb - xa) * k))))
    h = max(1, min(n, int(round((yb - ya) * k))))
    crop = cv2.resize(bgr[ya:yb, xa:xb], (w, h),
                      interpolation=cv2.INTER_AREA if k < 1 else cv2.INTER_LINEAR)
    can = np.full((n, n, 3), PAD_VALUE, dtype=np.uint8)
    px, py = int(round((xa - x0) * k)), int(round((ya - y0) * k))
    w, h = min(w, n - px), min(h, n - py)
    can[py:py + h, px:px + w] = crop[:h, :w]
    return can, k, x0, y0


class RoiDetector:
    """一台相機。cam = car_loc_multicam 的 EnvCamera (None = 沒校正, 不做 ROI);
    car = CarModel; det = 有 .imgsz 與 .detect(bgr) -> [Detection] 的偵測器。"""

    def __init__(self, cam, car, det, *, roi=True, roi_scale=18.0, roi_min=512,
                 roi_timeout=0.5, full_frame_period=1.0, forward_deg=0.0, log=print):
        self.cam, self.car, self.det = cam, car, det
        self.roi = bool(roi) and cam is not None and car is not None
        self.roi_scale = float(roi_scale)
        self.roi_min = int(roi_min)
        self.roi_timeout = float(roi_timeout)
        self.full_period = float(full_frame_period)
        self.phi = math.radians(float(forward_deg))
        self.log = log
        self.odom = None                 # (t, x, y, yaw, v, wz)
        self.last_full = -1e18
        self.clock_buf = []
        self.clock_offset = 0.0
        self.clock_locked = False
        self.n_img = self.n_det = self.n_roi = self.n_full = self.n_skip = 0
        self.infer_ms = 0.0

    # ------------------------------------------------------------------ 預測
    def set_odom(self, t, x, y, yaw, v, wz):
        self.odom = (float(t), float(x), float(y), float(yaw), float(v), float(wz))

    def predict(self, t):
        """影像那一刻車大概在哪 (等速外推)。太舊就回 None。"""
        if self.odom is None:
            return None
        t0, x, y, yaw, v, wz = self.odom
        dt = t - t0
        if abs(dt) > self.roi_timeout:
            return None
        h = yaw + self.phi
        return (x + v * math.cos(h) * dt, y + v * math.sin(h) * dt, yaw + wz * dt)

    def to_odom_clock(self, t):
        """影像時戳 -> odom 的時鐘 (只用在 ROI 預測)。實體系統對好時之後應該永遠是 0。"""
        if not self.clock_locked and self.odom is not None:
            self.clock_buf.append(t - self.odom[0])
            if len(self.clock_buf) >= CLOCK_SAMPLES:
                med = sorted(self.clock_buf)[len(self.clock_buf) // 2]
                if abs(med) > CLOCK_MAX_OFFSET:
                    self.clock_offset = med
                    self.log(f'影像時戳跟 odom 差 {med:+.1f} s —— 時鐘沒對好 (PTP / chrony)! '
                             'ROI 預測先扣掉它, 但融合那邊會整台丟掉, 要先修對時')
                self.clock_locked = True
        return t - self.clock_offset

    # ------------------------------------------------------------------ 主流程
    def process(self, bgr, t):
        """一張影像 (BGR, 任意解析度) + 曝光時刻 (s) -> (框 [(u1,v1,u2,v2,conf,cls)] (校正解析度),
        info dict: mode / roi / pred (影像像素) / sx, sy)。"""
        self.n_img += 1
        H, W = bgr.shape[:2]
        if self.cam is not None:
            sx, sy = self.cam.width / float(W), self.cam.height / float(H)
        else:
            sx = sy = 1.0

        roi = None
        pred = None
        st = self.predict(self.to_odom_clock(t)) if self.roi else None
        if st is not None:
            pred, _ = self.car.predict_bbox(self.cam, *st, jac=False)
            if pred is not None:
                roi = roi_window(pred / np.array([sx, sy, sx, sy]), W, H,
                                 self.roi_scale, self.roi_min)

        boxes = []
        due_full = t - self.last_full >= self.full_period or t < self.last_full
        mode = 'skip'
        if roi is not None:
            boxes = self.detect(bgr, roi)
            self.n_roi += 1
            mode = 'roi'
            full = not boxes and due_full        # ROI 裡沒有: 偶爾看一下整張
        else:
            # 沒有預測 (還沒初始化 / 預測太舊) -> 每張都跑整張;
            # 預測說車不在這台的畫面裡 -> 只偶爾跑
            full = st is None or due_full
            self.n_skip += int(not full)
        if full:
            boxes = self.detect(bgr, None)
            self.last_full = t
            self.n_full += 1
            mode = 'full'

        out = [(x1 * sx, y1 * sy, x2 * sx, y2 * sy, c, k) for x1, y1, x2, y2, c, k in boxes]
        self.n_det += int(bool(out))
        pred_img = None if pred is None else pred / np.array([sx, sy, sx, sy])
        return out, {'mode': mode, 'roi': roi, 'pred': pred_img, 'img_boxes': boxes,
                     'sx': sx, 'sy': sy}

    def detect(self, bgr, roi):
        """roi = None: 整張; (x0, y0, side): 那個視窗縮進 imgsz x imgsz 的畫布。"""
        import time
        if roi is None:
            img, k, ox, oy = bgr, 1.0, 0, 0
        else:
            img, k, ox, oy = make_canvas(bgr, roi, self.det.imgsz)
            if img is None:
                return []
        t0 = time.perf_counter()
        try:
            dets = self.det.detect(np.ascontiguousarray(img))
        except Exception as e:  # noqa: BLE001
            self.log(f'YOLO 推論失敗: {e}')
            return []
        self.infer_ms = 0.9 * self.infer_ms + 0.1 * (time.perf_counter() - t0) * 1e3
        return [((d.px - d.w / 2) / k + ox, (d.py - d.h / 2) / k + oy,
                 (d.px + d.w / 2) / k + ox, (d.py + d.h / 2) / k + oy, d.conf, d.cls)
                for d in dets]

    def stats_and_reset(self):
        s = dict(img=self.n_img, det=self.n_det, roi=self.n_roi, full=self.n_full,
                 skip=self.n_skip, infer_ms=self.infer_ms)
        self.n_img = self.n_det = self.n_roi = self.n_full = self.n_skip = 0
        return s
