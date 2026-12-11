#!/usr/bin/env python3
"""YOLO 偵測器: 只用 onnxruntime 的版本 (樹莓派上不用裝 torch / ultralytics)。

輸出跟 car_loc_camera.detector.CarDetector 一樣 (Detection: px, py, w, h, conf, cls,
原圖像素), 所以 roi.RoiDetector 兩個都能用。`make_detector()` 依模型與環境挑一個:

    *.onnx 且有 onnxruntime   -> OrtYolo (這裡)
    其他 (NCNN 資料夾、.pt)     -> CarDetector (ultralytics)

前處理照 ultralytics 的 LetterBox (等比縮放、置中補 114、BGR->RGB、/255)。
後處理支援兩種輸出:
  * (1, N, 6)        end-to-end 模型 (YOLO26 / YOLOv10, 現在的 best.onnx 就是 YOLO26n):
                     每列 [x1, y1, x2, y2, conf, cls], 已經做過 NMS
  * (1, 4+nc, A)     YOLOv8 / YOLO11 的原始輸出: [cx, cy, w, h, 各類分數], 這裡做 NMS
                     (YOLO26 用 nms=False 以外的預設匯出也是這種; real_car_v1_320.onnx 就是)
imgsz = 0 (預設): 用模型裡寫死的輸入大小 (512 / 320 ...), 換模型不用跟著改參數。
src/env_cam/test/test_env_cam_real.py 有拿它跟 ultralytics 比同一張圖的結果。
"""
from __future__ import annotations

import os

import numpy as np


class Detection:
    __slots__ = ('px', 'py', 'conf', 'w', 'h', 'cls')

    def __init__(self, px, py, conf, w, h, cls=0):
        self.px, self.py, self.conf, self.w, self.h, self.cls = px, py, conf, w, h, cls

    def __repr__(self):
        return f'Det({self.px:.1f},{self.py:.1f} {self.w:.0f}x{self.h:.0f} {self.conf:.2f})'


def letterbox(bgr, n):
    """-> (n x n 影像, 縮放 r, 左 pad, 上 pad)。跟 ultralytics LetterBox(auto=False, center=True) 一樣。"""
    import cv2
    h, w = bgr.shape[:2]
    r = min(n / h, n / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    dw, dh = (n - nw) / 2.0, (n - nh) / 2.0
    img = bgr
    if (w, h) != (nw, nh):
        img = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT,
                             value=(114, 114, 114))
    return img, r, left, top


class OrtYolo:

    def __init__(self, model_path: str, imgsz: int = 0, conf: float = 0.25,
                 class_id: int = -1, threads: int = 0, providers=None, iou: float = 0.7,
                 spin: bool = False):
        import onnxruntime as ort
        self.path = os.path.abspath(model_path)
        so = ort.SessionOptions()
        if threads > 0:
            so.intra_op_num_threads = int(threads)
        # spinning = 閒著的執行緒空轉等下一份工作。2026-12-10 在 Pi 5 實測 (YOLO26n 512, 4 執行緒):
        # 樹莓派閒著時 開 72 / 關 73 ms 一樣; 有別的程式佔 ~2 核時 開 266 / 關 155 ms。所以預設關。
        so.add_session_config_entry('session.intra_op.allow_spinning', '1' if spin else '0')
        avail = ort.get_available_providers()
        if providers is None:
            providers = [p for p in ('CUDAExecutionProvider', 'CPUExecutionProvider')
                         if p in avail]
        self.sess = ort.InferenceSession(self.path, so, providers=providers)
        self.inp = self.sess.get_inputs()[0]
        shp = self.inp.shape
        fixed = shp[2] if isinstance(shp[2], int) else None
        if int(imgsz) <= 0:                               # 0 = 照模型
            imgsz = fixed or 512
        if fixed is not None and int(imgsz) != fixed:
            raise ValueError(f'imgsz={imgsz} 跟模型的輸入 {shp} 不一樣 —— 用 --imgsz {fixed} (或 0 = 照模型)')
        self.imgsz = int(imgsz)
        self.conf = float(conf)
        self.iou = float(iou)
        self.class_id = int(class_id)
        self.half = 'float16' in self.inp.type

    def detect(self, bgr) -> list:
        img, r, left, top = letterbox(bgr, self.imgsz)
        x = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        if self.half:
            x = x.astype(np.float16)
        y = np.asarray(self.sess.run(None, {self.inp.name: np.ascontiguousarray(x)})[0],
                       dtype=np.float32)[0]
        if y.ndim != 2:
            return []
        if y.shape[1] == 6 and y.shape[0] != 6:          # end-to-end: (N, 6)
            rows = y[y[:, 4] >= self.conf]
            xyxy, conf, cls = rows[:, :4], rows[:, 4], rows[:, 5].astype(int)
        else:                                             # (4+nc, A): 原始輸出
            y = y.T
            scores = y[:, 4:]
            cls = scores.argmax(axis=1)
            conf = scores[np.arange(len(scores)), cls]
            keep = conf >= self.conf
            cxcywh, conf, cls = y[keep, :4], conf[keep], cls[keep]
            xyxy = np.concatenate([cxcywh[:, :2] - cxcywh[:, 2:] / 2,
                                   cxcywh[:, :2] + cxcywh[:, 2:] / 2], axis=1)
            if len(xyxy):
                import cv2
                idx = cv2.dnn.NMSBoxes(
                    [[float(a), float(b), float(c - a), float(d - b)] for a, b, c, d in xyxy],
                    conf.tolist(), self.conf, self.iou)
                idx = np.asarray(idx, dtype=int).reshape(-1)
                xyxy, conf, cls = xyxy[idx], conf[idx], cls[idx]
        H, W = bgr.shape[:2]
        out = []
        order = np.argsort(-conf)
        for i in order:
            if self.class_id >= 0 and int(cls[i]) != self.class_id:
                continue
            x1, y1, x2, y2 = xyxy[i]
            x1 = min(max((x1 - left) / r, 0.0), W)
            x2 = min(max((x2 - left) / r, 0.0), W)
            y1 = min(max((y1 - top) / r, 0.0), H)
            y2 = min(max((y2 - top) / r, 0.0), H)
            out.append(Detection(0.5 * (x1 + x2), 0.5 * (y1 + y2), float(conf[i]),
                                 x2 - x1, y2 - y1, int(cls[i])))
        return out


class BlobDetector:
    """測試用 (backend='blob'): 畫面裡最大的亮白色區塊 = 車。不需要模型, 用來在沒有 YOLO 的地方
    測整條流程 (ROI、UDP、bridge、融合) —— 例如 tools 的合成影像, 或 webcam 前面拿一張白紙。"""

    def __init__(self, imgsz=512, thresh=200):
        self.imgsz = int(imgsz)
        self.thresh = int(thresh)
        self.path = 'blob'

    def detect(self, bgr) -> list:
        import cv2
        m = (bgr.min(axis=2) > self.thresh).astype(np.uint8)
        n, _, st, _ = cv2.connectedComponentsWithStats(m)
        if n <= 1:
            return []
        i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        x, y, w, h, area = st[i]
        if area < 4:
            return []
        return [Detection(x + w / 2, y + h / 2, 0.9, float(w), float(h), 0)]


def make_detector(model_path: str, imgsz: int = 0, conf: float = 0.25,
                  class_id: int = -1, backend: str = 'auto', threads: int = 0, spin: bool = False):
    """backend: auto | ort | ultralytics | blob (測試用)。imgsz 0 = 照模型 (ultralytics / blob 用 512)"""
    if backend == 'blob':
        return BlobDetector(imgsz if imgsz > 0 else 512)
    use_ort = backend == 'ort'
    if backend == 'auto':
        try:
            import onnxruntime  # noqa: F401
            use_ort = model_path.endswith('.onnx') and os.path.isfile(model_path)
        except ImportError:
            use_ort = False
    if use_ort:
        return OrtYolo(model_path, imgsz=imgsz, conf=conf, class_id=class_id, threads=threads,
                       spin=spin)
    from car_loc_camera.detector import CarDetector
    return CarDetector(model_path=model_path, imgsz=imgsz if imgsz > 0 else 512, conf=conf,
                       class_id=class_id)
