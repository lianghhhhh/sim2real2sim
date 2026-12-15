#!/usr/bin/env python3
"""實體環境相機 (src/env_cam: pi / car / main_pc) 的離線測試 (不需要相機、樹莓派、Isaac)。

    python3 src/env_cam/test/test_env_cam_real.py          # 在 sim2real2sim 容器裡 (有 ROS + OpenCV)
    python3 -m pytest src/env_cam/test/test_env_cam_real.py

需要 ROS (rclpy / cv_bridge) 或 ultralytics 的測試, 沒有的話會跳過 (印 SKIP)。
"""
from __future__ import annotations

import json
import math
import os
import socket
import sys
import tempfile
import threading
import time
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ENVC = os.path.abspath(os.path.join(HERE, '..'))           # src/env_cam
SRC = os.path.abspath(os.path.join(ENVC, '..'))
for p in (os.path.join(ENVC, 'pi'), os.path.join(ENVC, 'car'), os.path.join(ENVC, 'main_pc', 'tools'),
          os.path.join(SRC, 'car_loc_multicam'), os.path.join(SRC, 'car_loc_camera')):
    if p not in sys.path:
        sys.path.insert(0, p)

from car_loc_multicam.camera_model import EnvCamera, load_cameras  # noqa: E402
from car_loc_multicam.car_model import CarModel  # noqa: E402
from env_cam_pi import common  # noqa: E402
from env_cam_pi import udp_protocol as proto  # noqa: E402
from env_cam_pi.roi import RoiDetector, make_canvas  # noqa: E402

ISAAC_CAMS = os.path.join(SRC, 'car_loc_multicam', 'config', 'env_cameras.yaml')
ISAAC_CAR = os.path.join(SRC, 'car_loc_multicam', 'config', 'car_model.yaml')
MODEL = os.path.join(SRC, 'car_loc_camera', 'resource', 'best.onnx')


class Skip(Exception):
    pass


# --------------------------------------------------------------------------- 工具
def render(cam, car, pose, W=None, H=None):
    """灰底 + 車的凸包投影塗白。回傳 (影像, 外接框)。"""
    import cv2
    W = W or cam.width
    H = H or cam.height
    img = np.full((H, W, 3), 60, np.uint8)
    Pw, _ = car.world_points(*pose)
    Pc = cam.to_cam(Pw)
    if np.any(Pc[:, 2] < 0.05):
        return img, None
    uv = cam.project(Pc) * np.array([W / cam.width, H / cam.height])
    hull = cv2.convexHull(np.round(uv * 16).astype(np.int32))
    cv2.fillPoly(img, [hull], (255, 255, 255), lineType=cv2.LINE_8, shift=4)
    return img, car.predict_bbox(cam, *pose, jac=False)[0]


class BlobDetector:
    """假的 YOLO: 找白色區塊的外接框 (畫布像素)。"""
    imgsz = 512

    def detect(self, bgr):
        import cv2
        from env_cam_pi.yolo_ort import Detection
        m = (bgr[:, :, 0] > 200).astype(np.uint8)
        if m.sum() < 3:
            return []
        x, y, w, h = cv2.boundingRect(m)
        return [Detection(x + w / 2, y + h / 2, 0.9, w, h, 0)]


# --------------------------------------------------------------------------- 測試
def test_protocol_roundtrip():
    b = proto.encode_det('env_cam_3', 1764650000123456789, [(1.234, 2, 30.5, 40, 0.876543, 0)],
                          seq=7, mode='roi', inf_ms=81.27, exp_us=3000, host='env-cam-3')
    m = proto.decode(b)
    assert m['type'] == 'det' and m['cam'] == 'env_cam_3' and m['t_ns'] == 1764650000123456789
    assert m['boxes'][0][:4] == [1.23, 2.0, 30.5, 40.0] and m['seq'] == 7
    o = proto.decode(proto.encode_odom(5, 1.0, 2.0, 0.5, 0.3, -0.1))
    assert o['type'] == 'odom' and o['v'] == 0.3 and o['wz'] == -0.1 and o['pv'] == 1
    assert proto.decode(b'garbage') is None and proto.decode(b'{"type":"x"}') is None
    assert len(b) < 400


def test_protocol_copies_identical():
    """udp_protocol.py 在樹莓派 (pi/) 與車上 (car/) 各一份, 內容必須一樣。"""
    a = open(os.path.join(ENVC, 'pi', 'env_cam_pi', 'udp_protocol.py'), 'rb').read()
    b = open(os.path.join(ENVC, 'car', 'env_cam_car', 'udp_protocol.py'), 'rb').read()
    assert a == b, '兩份 udp_protocol.py 不一樣: 改了一份要複製到另一份'


def test_sensor_time():
    now_boot = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    rt = common.sensor_to_realtime_ns(now_boot, 0.0)
    assert abs(rt - time.time_ns()) < 5e6, (rt - time.time_ns()) / 1e6
    # 曝光 4 ms, 時戳 = 曝光結束 -> 中點早 2 ms
    rt2 = common.sensor_to_realtime_ns(now_boot, 4000.0, -0.5)
    assert abs((rt - rt2) - 2_000_000) < 1e6


def test_roi_matches_detector_node():
    """同一張圖、同一個預測, 本 package 的 RoiDetector 跟 car_loc_multicam 的 detector_node 給的框一模一樣。"""
    try:
        from cv_bridge import CvBridge
        from car_loc_multicam import detector_node as dn
    except ImportError as e:
        raise Skip(f'沒有 ROS ({e})')
    cams = load_cameras(ISAAC_CAMS)
    car = CarModel.from_yaml(ISAAC_CAR)
    det = BlobDetector()
    bridge = CvBridge()
    rng = np.random.default_rng(1)
    n_cmp = 0
    modes = set()
    for trial in range(40):
        cam = cams[trial % len(cams)]
        pose = (rng.uniform(-4, 4), rng.uniform(-2.8, 2.8), rng.uniform(-math.pi, math.pi))
        img, _ = render(cam, car, pose, W=728, H=544)          # 半解析度: 也測換算
        # 三種預測: 準的 / 偏一點 / 沒有 / 太舊
        kind = trial % 4
        odom = None
        if kind == 0:
            odom = (10.0, *pose, 0.4, 0.1)
        elif kind == 1:
            odom = (10.0, pose[0] + 0.15, pose[1] - 0.1, pose[2] + 0.05, 0.0, 0.0)
        elif kind == 3:
            odom = (8.0, *pose, 0.0, 0.0)
        t = 10.02
        # --- 我的
        mine = RoiDetector(cam, car, det, roi_scale=18.0, roi_min=512, roi_timeout=0.5,
                           full_frame_period=1.0, log=lambda *_: None)
        mine.last_full = 9.5                  # 讓「該跑整張了嗎」兩邊一樣
        if odom:
            mine.set_odom(*odom)
        out_mine, info = mine.process(img, t)
        modes.add(info['mode'])
        # --- 原本的節點 (假的 self)
        pubs = []
        s = dn.CamState(cam)
        s.pub = types.SimpleNamespace(publish=pubs.append)
        s.last_full = 9.5
        fake = types.SimpleNamespace(
            min_dt=0.0, bridge=bridge, roi=True, car=car, roi_scale=18.0, roi_min=512,
            full_period=1.0, roi_timeout=0.5, phi=0.0, det=det, infer_ms=0.0, debug=False,
            odom=odom, get_logger=lambda: types.SimpleNamespace(warn=print, error=print, info=print))
        for m in ('_predict', '_to_odom_clock', '_detect', '_canvas'):
            setattr(fake, m, types.MethodType(getattr(dn.MultiCamDetector, m), fake))
        msg = bridge.cv2_to_imgmsg(img, encoding='bgr8')
        msg.header.stamp.sec, msg.header.stamp.nanosec = 10, 20_000_000
        dn.MultiCamDetector.on_image(fake, msg, s)
        from car_loc_multicam import bbox_msg
        ref = [(b, c) for b, c in bbox_msg.decode(pubs[0])]
        assert len(ref) == len(out_mine), (trial, ref, out_mine)
        for (bref, cref), bm in zip(ref, out_mine):
            assert np.allclose(bref, bm[:4], atol=1e-3), (trial, bref, bm)
        n_cmp += 1
    assert n_cmp == 40 and {'roi', 'full'} <= modes, modes


def test_roi_finds_car():
    """ROI 模式下框跟真正的外接框差 < 3 px (全解析度, 假偵測器)。"""
    cams = load_cameras(ISAAC_CAMS)
    car = CarModel.from_yaml(ISAAC_CAR)
    rng = np.random.default_rng(2)
    errs = []
    for trial in range(30):
        cam = cams[trial % len(cams)]
        pose = (rng.uniform(-4, 4), rng.uniform(-2.8, 2.8), rng.uniform(-math.pi, math.pi))
        img, box = render(cam, car, pose)
        if box is None or box[0] < 0 or box[1] < 0 or box[2] > cam.width or box[3] > cam.height:
            continue
        r = RoiDetector(cam, car, BlobDetector(), log=lambda *_: None)
        r.set_odom(1.0, *pose, 0.0, 0.0)
        out, info = r.process(img, 1.0)
        assert info['mode'] == 'roi' and out
        # 畫布縮小 k 倍: 假偵測器的框邊量化成 1/k px, 再加上縮小時邊緣變暗被門檻切掉 ~1 畫布 px
        k = 512.0 / info['roi'][2]
        errs.append(np.abs(np.array(out[0][:4]) - box).max() * k)
    assert len(errs) > 10 and max(errs) < 2.5, max(errs)       # 畫布像素


def test_ort_matches_ultralytics():
    try:
        import ultralytics  # noqa: F401
        import onnxruntime  # noqa: F401
    except ImportError as e:
        raise Skip(str(e))
    import cv2
    from car_loc_camera.detector import CarDetector
    from env_cam_pi.yolo_ort import OrtYolo
    cams = load_cameras(ISAAC_CAMS)
    car = CarModel.from_yaml(ISAAC_CAR)
    imgs = []
    img, _ = render(cams[0], car, (1.0, 0.5, 0.3))
    imgs.append(img)
    p = os.path.join(SRC, '..', 'image.png')
    if os.path.exists(p):
        imgs.append(cv2.imread(p))
    can, *_ = make_canvas(imgs[0], (300, 200, 900), 512)
    imgs.append(can)
    ref = CarDetector(model_path=MODEL, imgsz=512, conf=0.01)
    mine = OrtYolo(MODEL, imgsz=512, conf=0.01, providers=['CPUExecutionProvider'])
    n = 0
    for im in imgs:
        a = sorted(ref.detect(im), key=lambda d: -d.conf)[:15]
        b = sorted(mine.detect(im), key=lambda d: -d.conf)[:15]
        for da in a:
            best = min(b, key=lambda db: abs(db.px - da.px) + abs(db.py - da.py), default=None)
            assert best is not None
            assert abs(best.px - da.px) < 1.0 and abs(best.py - da.py) < 1.0, (da, best)
            assert abs(best.w - da.w) < 1.5 and abs(best.conf - da.conf) < 0.02, (da, best)
            n += 1
    assert n > 0, '兩邊都沒有任何框, 測不到東西'


def _synthetic_board_views(K, gen_project, size, n=25, seed=0):
    rng = np.random.default_rng(seed)
    cols, rows, sq = 9, 6, 0.03
    obj = np.zeros((cols * rows, 3))
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * sq
    objpts, imgpts = [], []
    W, H = size
    tries = 0
    while len(objpts) < n and tries < 2000:
        tries += 1
        rvec = rng.normal(0, 0.35, 3)
        z = rng.uniform(0.35, 0.9)
        # 把板子放到畫面的隨機位置 (含角落)
        u, v = rng.uniform(0.05, 0.95) * W, rng.uniform(0.05, 0.95) * H
        ray = np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0])
        tvec = ray * z - np.array([cols * sq / 2, rows * sq / 2, 0.0])
        # 光軸外 ~40° 以內 (一般模型的多項式在更外面會折回來, 那種對應點物理上不存在)
        import cv2
        Rm, _ = cv2.Rodrigues(rvec)
        Pc = obj @ Rm.T + tvec
        if np.any(Pc[:, 2] < 0.1) or np.hypot(Pc[:, 0] / Pc[:, 2], Pc[:, 1] / Pc[:, 2]).max() > 0.85:
            continue
        uv = gen_project(obj, rvec, tvec)
        if uv is None or np.any(~np.isfinite(uv)) or uv[:, 0].min() < 2 or uv[:, 1].min() < 2 \
                or uv[:, 0].max() > W - 2 or uv[:, 1].max() > H - 2:
            continue
        objpts.append(obj.copy())
        imgpts.append(uv + rng.normal(0, 0.1, uv.shape))
    return objpts, imgpts


def test_intrinsics_kb_and_standard_lens():
    import cv2
    import calib_intrinsics as ci
    size = (1456, 1088)
    K = np.array([[812.0, 0, 731.2], [0, 811.5, 541.7], [0, 0, 1.0]])
    # (a) 鏡頭本身是 KB 模型
    k_true = np.array([0.02, -0.01, 0.004, -0.001])
    objpts, imgpts = _synthetic_board_views(
        K, lambda o, r, t: ci.kb_project(o, r, t, K, k_true), size)
    res = ci.calibrate(objpts, imgpts, size, log=lambda *_: None)
    assert res['rms'] < 0.2, res['rms']
    _check_same_projection(res['K'], res['k4'], K, lambda P: _kb(P, K, k_true), size, tol=0.8,
                           r_max=_rmax(imgpts, K))
    # (b) 一般鏡頭 (桶形 + 一點切向): 換算成 KB 之後還是 < 0.5 px
    D = np.array([-0.28, 0.09, 0.0004, -0.0003, -0.012])

    def proj_std(o, r, t):
        p, _ = cv2.projectPoints(o, r, t, K, D)
        return p.reshape(-1, 2)
    objpts, imgpts = _synthetic_board_views(K, proj_std, size, seed=1)
    res = ci.calibrate(objpts, imgpts, size, log=lambda *_: None)
    assert res['rms'] < 0.4, res['rms']
    _check_same_projection(res['K'], res['k4'], K,
                           lambda P: cv2.projectPoints(P, np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2),
                           size, tol=1.0, r_max=_rmax(imgpts, K))


def _kb(P, K, k):
    a, b = P[:, 0] / P[:, 2], P[:, 1] / P[:, 2]
    r = np.hypot(a, b)
    th = np.arctan(r)
    t2 = th * th
    thd = th * (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)
    s = np.where(r > 1e-12, thd / np.maximum(r, 1e-12), 1.0)
    return np.stack([K[0, 0] * a * s + K[0, 2], K[1, 1] * b * s + K[1, 2]], axis=1)


def _rmax(imgpts, K):
    a = np.concatenate(imgpts)
    return float(np.hypot((a[:, 0] - K[0, 2]) / K[0, 0], (a[:, 1] - K[1, 2]) / K[1, 1]).max())


def _check_same_projection(K_est, k_est, K_true, true_proj, size, tol=0.3, r_max=9.9):
    """畫面內的視線方向, 估的模型跟真的模型投影差 < tol px (用 camera_model 的 EnvCamera)。"""
    W, H = size
    cam = EnvCamera('t', width=W, height=H, fx=K_est[0, 0], fy=K_est[1, 1], cx=K_est[0, 2] + 0.5,
                    cy=K_est[1, 2] + 0.5, R_cw=np.eye(3), center=np.zeros(3), fisheye_k=list(k_est))
    # 在方向空間取樣, 真模型與估的模型各投影一次 (估的是連續像素慣例, -0.5 換回 OpenCV)
    dirs = np.array([[a, b, 1.0] for a in np.linspace(-0.85, 0.85, 15) for b in np.linspace(-0.62, 0.62, 12)])
    uv_true = true_proj(dirs)
    inside = (uv_true[:, 0] > 20) & (uv_true[:, 0] < W - 20) & (uv_true[:, 1] > 20) & (uv_true[:, 1] < H - 20)
    # 只比有拍到角點的範圍 (外面是外插, 實際校正時 calib_intrinsics 會叫你補拍角落)
    inside &= np.hypot((uv_true[:, 0] - K_true[0, 2]) / K_true[0, 0],
                       (uv_true[:, 1] - K_true[1, 2]) / K_true[1, 1]) <= r_max
    uv_est = cam.project(dirs[inside]) - 0.5
    d = uv_est - uv_true[inside]
    # 主點 (cx, cy) 跟每張板子的姿態本來就有點互相抵換 (±1~2 px 很常見); 它等於相機轉一個極小的角度,
    # 裝上天花板後外參校正會整個吃掉。所以扣掉整體平移再看形狀 (畸變 + 焦距) 對不對。
    shift = d.mean(axis=0)
    err = np.linalg.norm(d - shift, axis=1)
    assert inside.sum() > 40, inside.sum()
    assert np.linalg.norm(shift) < 3.0, shift
    assert err.max() < tol and err.mean() < 0.45 * tol, (err.max(), err.mean(), shift)


def test_extrinsics_synthetic():
    import calib_extrinsics as ce
    cfg_cams = load_cameras(ISAAC_CAMS)
    import yaml
    raw = yaml.safe_load(open(ISAAC_CAMS))
    defaults = {k: v for k, v in raw.items() if k != 'cameras'}
    rng = np.random.default_rng(3)
    for idx in (0, 1, 6):
        c = dict(raw['cameras'][idx])
        c['fisheye_k'] = [0.015, -0.006, 0.001, 0.0]
        truth = EnvCamera.from_dict(c, defaults)
        # 地上 0.75 m 一格的標記點, 留下畫面裡的
        obj, pix = [], []
        for x in np.arange(-4.5, 4.6, 0.75):
            for y in np.arange(-3.0, 3.1, 0.75):
                P = np.array([[x, y, 0.0]])
                Pc = truth.to_cam(P)
                if Pc[0, 2] < 0.3:
                    continue
                uv = truth.project(Pc)[0]
                if 10 < uv[0] < truth.width - 10 and 10 < uv[1] < truth.height - 10:
                    obj.append([x, y, 0.0])
                    pix.append(uv + rng.normal(0, 0.4, 2))
        obj, pix = np.array(obj), np.array(pix)
        pix[3] += [60.0, -40.0]                      # 一個點錯的
        cdict = {k: c[k] for k in ('name',)}
        cdict.update(fx=c['fx'], fy=c['fy'], cx=c['cx'], cy=c['cy'], fisheye_k=c['fisheye_k'],
                     width=defaults['width'], height=defaults['height'])
        rvec, tvec, mask = ce.solve(obj, pix, cdict)
        assert not mask[3] and mask.sum() == len(obj) - 1, (idx, mask)
        est = ce.make_cam(cdict, defaults, rvec, tvec)
        assert np.linalg.norm(est.center - truth.center) < 0.02, (idx, est.center, truth.center)
        dR = est.R_cw @ truth.R_cw.T
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2))))
        assert ang < 0.1, (idx, ang)
        uv = ce.project(est, obj[mask])
        assert np.sqrt(np.mean(np.sum((uv - pix[mask]) ** 2, axis=1))) < 1.0
    del cfg_cams


def test_markers_to_map():
    import markers_to_map as mm
    from markers_io import read_markers, write_markers
    rng = np.random.default_rng(4)
    th, t = math.radians(27.0), np.array([1.3, -0.7])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    tape = {str(i): [float(x), float(y), 0.0] for i, (x, y) in
            enumerate([(0, 0), (1, 0), (2, 0), (0, 1), (1, 1), (2, 1), (0, 2), (1, 2), (2, 2), (5, 4)])}
    with tempfile.TemporaryDirectory() as d:
        write_markers(os.path.join(d, 'tape.csv'), tape)
        with open(os.path.join(d, 'car.csv'), 'w') as f:
            f.write('id,x,y,yaw_deg,n,std_mm\n')
            for k in ('0', '2', '6', '9'):
                p = R @ np.array(tape[k][:2]) + t + rng.normal(0, 0.003, 2)
                f.write(f'{k},{p[0]:.4f},{p[1]:.4f},{math.degrees(th):.2f},60,1.0\n')
        import contextlib
        import io
        with contextlib.redirect_stdout(io.StringIO()):
            assert mm.main(['--tape', os.path.join(d, 'tape.csv'), '--car', os.path.join(d, 'car.csv'),
                            '-o', os.path.join(d, 'map.csv')]) == 0
        out = read_markers(os.path.join(d, 'map.csv'))
    for k, (x, y, _) in tape.items():
        p = R @ np.array([x, y]) + t
        assert np.hypot(out[k][0] - p[0], out[k][1] - p[1]) < 0.01, (k, out[k], p)


def test_autolabel_and_dataset():
    import cv2
    import autolabel as al
    import make_yolo_dataset as md
    from env_cam_pi.sources import frame_name
    cams = load_cameras(ISAAC_CAMS)
    car = CarModel.from_yaml(ISAAC_CAR)
    cam = cams[1]
    with tempfile.TemporaryDirectory() as d:
        fr = os.path.join(d, 'frames')
        os.makedirs(fr)
        poses = []
        truth = {}
        t0 = 1764650000.0
        for i in range(200):           # 車慢慢繞圈, 50 Hz 的位姿
            t = t0 + i * 0.02
            pose = (1.0 * math.cos(0.3 * i * 0.02), 1.0 * math.sin(0.3 * i * 0.02), 0.3 * i * 0.02 + 1.57)
            poses.append(dict(k='gt', t=t, x=pose[0], y=pose[1], yaw=pose[2]))
        for i in range(0, 200, 10):     # 5 Hz 的照片, 時戳在兩個位姿中間
            t = t0 + i * 0.02 + 0.01
            a = 0.3 * (t - t0)
            pose = (math.cos(a), math.sin(a), a + 1.57)
            img, box = render(cam, car, pose)
            name = frame_name(cam.name, int(round(t * 1e9)))
            cv2.imwrite(os.path.join(fr, name), img, [cv2.IMWRITE_JPEG_QUALITY, 98])
            truth[os.path.splitext(name)[0]] = box
        with open(os.path.join(d, 'rec.jsonl'), 'w') as f:
            for p in poses:
                f.write(json.dumps(p) + '\n')
        import contextlib
        import io
        out = os.path.join(d, 'al')
        with contextlib.redirect_stdout(io.StringIO()):
            al.main(['--frames', fr, '--poses', os.path.join(d, 'rec.jsonl'), '--cameras', ISAAC_CAMS,
                     '--car-model', ISAAC_CAR, '--out', out])
        n = 0
        for stem, box in truth.items():
            lf = os.path.join(out, 'labels', stem + '.txt')
            assert os.path.exists(lf), stem
            c, cx, cy, w, h = map(float, open(lf).read().split())
            W, H = cam.width, cam.height
            got = np.array([(cx - w / 2) * W, (cy - h / 2) * H, (cx + w / 2) * W, (cy + h / 2) * H])
            assert np.abs(got - box).max() < 0.5, (stem, got, box)   # 線性內插的誤差
            n += 1
        assert n == 20
        ds = os.path.join(d, 'ds')
        with contextlib.redirect_stdout(io.StringIO()):
            md.main([out, '--out', ds, '--canvases', '2', '--val-frac', '0.0',
                     '--imgsz', '512', '--roi-scale', '18', '--roi-min', '512'])   # Isaac 的車與模型
        # 畫布裡的 label 要框住白色的車 (±2 px)
        imd = os.path.join(ds, 'train', 'images')
        checked = 0
        for fn in sorted(os.listdir(imd)):
            if '_roi' not in fn:
                continue
            img = cv2.imread(os.path.join(imd, fn))
            m = (img[:, :, 0] > 200).astype(np.uint8)
            x, y, w, h = cv2.boundingRect(m)
            c, cx, cy, bw, bh = map(float, open(os.path.join(ds, 'train', 'labels',
                                                             fn[:-4] + '.txt')).read().split())
            S = img.shape[1]
            lab = np.array([(cx - bw / 2) * S, (cy - bh / 2) * S, (cx + bw / 2) * S, (cy + bh / 2) * S])
            assert np.abs(lab - [x, y, x + w, y + h]).max() < 2.5, (fn, lab, (x, y, x + w, y + h))
            assert 12 < max(bw, bh) * S < 60
            checked += 1
        assert checked >= 20


def test_real_config_names():
    """實體相機的名字 cam0..cam7 (= pis.conf, 樹莓派送框用的名字) 對到 Isaac 的 env_cam_0..7:
    同一個位置, 而且框的 topic 沿用 /env_cam_i/car_bbox (融合、calibrate_env_pkg、record_bbox 都訂這個)。"""
    real = load_cameras(os.path.join(ENVC, 'config', 'env_cameras_real.yaml'))
    sim = load_cameras(os.path.join(SRC, 'car_loc_multicam', 'config', 'env_cameras.yaml'))
    assert [c.name for c in real] == [f'cam{i}' for i in range(8)]
    for i, (r, s) in enumerate(zip(real, sim)):
        assert s.name == f'env_cam_{i}'
        assert r.detection_topic == s.detection_topic == f'/env_cam_{i}/car_bbox'
    from pis_view import read_pis_conf
    conf = read_pis_conf(os.path.join(ENVC, 'main_pc', 'setup', 'pis.conf'))
    assert {n for n, _ in conf} <= {c.name for c in real}, \
        'pis.conf 的名字要跟 env_cameras_real.yaml 一樣 (不然 bridge 會丟掉框)'
    # make_yolo_dataset 的預設 ROI 參數 = 樹莓派執行時的 (pis.conf 的 PI_EXTRA_ARGS)
    import re
    import make_yolo_dataset as md
    txt = open(os.path.join(ENVC, 'main_pc', 'setup', 'pis.conf'), encoding='utf-8').read()
    extra = re.search(r'^PI_EXTRA_ARGS=(.*)$', txt, re.M).group(1)
    d = md.build_parser().parse_args(['x', '--out', 'y'])
    for flag, val in (('--roi-scale', d.roi_scale), ('--roi-min', d.roi_min)):
        m = re.search(re.escape(flag) + r'\s+(\S+)', extra)
        assert m and float(m.group(1)) == float(val), \
            f'pis.conf 的 {flag} 跟 make_yolo_dataset.py 的預設 ({val}) 不一樣: 訓練集會跟執行時的畫布不同'


def test_bridge_udp():
    """樹莓派的 UDP 框 -> /env_cam_x/car_bbox; /fusion_loc/odom -> UDP 回送到送框的位址。"""
    _bridge_udp('env_cam_5', [])


def test_bridge_udp_real_names():
    """bridge 讀實體的 env_cameras_real.yaml: 樹莓派送 'cam5' -> /env_cam_5/car_bbox (frame_id cam5)。"""
    _bridge_udp('cam5', ['-p', 'cameras_file:=' + os.path.join(ENVC, 'config', 'env_cameras_real.yaml')])


def _bridge_udp(cam, extra):
    try:
        import rclpy
        from geometry_msgs.msg import PolygonStamped
        from nav_msgs.msg import Odometry
        from env_cam_car.bridge_node import EnvCamBridge
    except ImportError as e:
        raise Skip(f'沒有 ROS ({e})')
    os.environ.setdefault('ROS_DOMAIN_ID', '91')
    rclpy.init(args=['--ros-args', '-p', 'det_port:=47890', '-p', 'odom_rate:=0.0',
                     '-p', 'status_period:=100.0'] + extra)
    try:
        br = EnvCamBridge()
        other = rclpy.create_node('t_env_cam')
        got = []
        other.create_subscription(PolygonStamped, '/env_cam_5/car_bbox', got.append, 10)
        pub = other.create_publisher(Odometry, '/fusion_loc/odom', 10)
        ex = rclpy.executors.MultiThreadedExecutor()
        ex.add_node(br)
        ex.add_node(other)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        pi = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        pi.bind(('127.0.0.1', 0))
        pi.settimeout(0.2)
        t_ns = 1764650000_123456789
        deadline = time.time() + 10
        while not got and time.time() < deadline:
            pi.sendto(proto.encode_det(cam, t_ns, [(10, 20, 30, 45, 0.9, 0)], seq=1),
                      ('127.0.0.1', 47890))
            time.sleep(0.3)
        assert got, f'{cam} 的框沒出現在 /env_cam_5/car_bbox'
        m = got[0]
        assert m.header.frame_id == cam
        assert m.header.stamp.sec == 1764650000 and m.header.stamp.nanosec == 123456789
        pts = m.polygon.points
        assert (pts[0].x, pts[0].y, pts[1].x, pts[1].y) == (10.0, 20.0, 30.0, 45.0)
        assert abs(pts[0].z - 0.9) < 1e-6
        od = Odometry()
        od.header.stamp.sec, od.header.stamp.nanosec = 12, 5
        od.pose.pose.position.x, od.pose.pose.position.y = 1.5, -2.0
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = math.sin(0.25), math.cos(0.25)
        od.twist.twist.linear.x = 0.4
        rx = None
        deadline = time.time() + 5
        while rx is None and time.time() < deadline:
            pub.publish(od)
            try:
                data, _ = pi.recvfrom(4096)
                rx = proto.decode(data)
            except socket.timeout:
                pass
        assert rx and rx['type'] == 'odom', '沒收到回送的位置'
        assert rx['t_ns'] == 12_000_000_005 and abs(rx['yaw'] - 0.5) < 1e-6 and rx['v'] == 0.4
        ex.shutdown()
        br.destroy_node()
        other.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_pi_main_offline():
    """pi_main 整支跑一遍 (資料夾當相機, 假的 bridge), 收到的 UDP 框對得上。"""
    import cv2
    from env_cam_pi import pi_main
    from env_cam_pi.sources import frame_name
    cams = load_cameras(ISAAC_CAMS)
    car = CarModel.from_yaml(ISAAC_CAR)
    cam = cams[2]
    try:
        import onnxruntime  # noqa: F401
    except ImportError as e:
        raise Skip(str(e))
    with tempfile.TemporaryDirectory() as d:
        fr = os.path.join(d, 'frames')
        os.makedirs(fr)
        for i in range(6):
            img, _ = render(cam, car, (0.5 * i - 1.0, 1.0, 0.0))
            cv2.imwrite(os.path.join(fr, frame_name(cam.name, 1764650000_000000000 + i * 100_000_000)), img)
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(('127.0.0.1', 0))
        rx.settimeout(0.5)
        port = rx.getsockname()[1]
        rc = pi_main.main(['--name', cam.name, '--cameras', ISAAC_CAMS, '--car-model', ISAAC_CAR,
                           '--model', MODEL, '--backend', 'ort', '--source', f'dir:{fr}', '--fps', '0',
                           '--bridge', f'127.0.0.1:{port}', '--odom-port', '0', '--preview-port', '0',
                           '--record', os.path.join(d, 'rec'), '--record-when', 'all',
                           '--record-hz', '100', '--status-period', '100'])
        assert rc == 0
        msgs = []
        while True:
            try:
                msgs.append(proto.decode(rx.recvfrom(4096)[0]))
            except socket.timeout:
                break
        assert len(msgs) == 6, len(msgs)
        assert [m['t_ns'] for m in msgs] == [1764650000_000000000 + i * 100_000_000 for i in range(6)]
        assert all(m['cam'] == cam.name and m['mode'] == 'full' for m in msgs)
        assert len(os.listdir(os.path.join(d, 'rec'))) == 6


# --------------------------------------------------------------------------- 執行
if __name__ == '__main__':
    tests = [(k, v) for k, v in list(globals().items()) if k.startswith('test_') and callable(v)]
    only = sys.argv[1:]
    fail = 0
    for name, fn in tests:
        if only and not any(o in name for o in only):
            continue
        t0 = time.time()
        try:
            fn()
            print(f'PASS {name} ({time.time() - t0:.1f} s)', flush=True)
        except Skip as e:
            print(f'SKIP {name}: {e}', flush=True)
        except Exception as e:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            print(f'FAIL {name}: {e}', flush=True)
            fail += 1
    sys.exit(1 if fail else 0)
else:
    import pytest

    _orig = Skip

    def _wrap(fn):
        def w():
            try:
                fn()
            except _orig as e:
                pytest.skip(str(e))
        w.__name__ = fn.__name__
        return w
    for _k, _v in list(globals().items()):
        if _k.startswith('test_') and callable(_v):
            globals()[_k] = _wrap(_v)
