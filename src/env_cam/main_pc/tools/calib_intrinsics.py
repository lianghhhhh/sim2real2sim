#!/usr/bin/env python3
"""相機內參校正 (棋盤格) -> env_cameras_real.yaml 的 fx fy cx cy fisheye_k。

    python3 tools/calib_intrinsics.py --name env_cam_0 --board 9x6 --square 0.030 \\
        car_run_data/env_cam/intrinsics/env_cam_0/*.png --write

照片怎麼拍: 樹莓派開 `--no-detect` 模式, 瀏覽器開 http://<樹莓派>:8080/, 拿棋盤格在相機前
換位置、換角度, 每換一次按「存一張全解析度 PNG」。20~30 張, **四個角落與邊緣都要有**
(畸變在邊緣最大), 板子要傾斜 (不要都正對相機), 整塊板子都要在畫面裡。
--board 是**內角點**數 (格子數 - 1), 例如 10x7 格的板子給 9x6。--square 是一格的邊長 (m)。

為什麼輸出是魚眼 (Kannala-Brandt) 模型
--------------------------------------
car_loc_multicam 的 camera_model.py 只支援「純針孔」與「魚眼 k1..k4」兩種 (沒有 OpenCV 一般
的 k1 k2 p1 p2 k3)。為了不改它, 這裡:
  1. 先用一般模型校正 (最穩定), 2. 把它換算成 k1..k4 (在整個畫面上擬合 θd(θ), 是線性最小平方),
  3. 也直接試 cv2.fisheye.calibrate; 兩個都拿去投影棋盤格角點, 誤差小的那個寫進去。
k1..k4 可以表示任何「徑向」畸變 (廣角鏡頭也可以), 只有切向畸變 (p1 p2, 通常很小) 表示不了
—— 會印出它造成多少 px 的差。

像素慣例: OpenCV 的角點是「像素中心 = 整數」, camera_model.py / YOLO 是「像素左緣 = 整數」,
所以寫進 yaml 的 cx cy 會 + 0.5。
"""
from __future__ import annotations

import argparse
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import envcam_yaml  # noqa: E402


def find_corners(path, board):
    import cv2
    img = cv2.imread(path)
    if img is None:
        return None, None
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ok, c = False, None
    if hasattr(cv2, 'findChessboardCornersSB'):
        ok, c = cv2.findChessboardCornersSB(
            gray, board, flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE
            | cv2.CALIB_CB_ACCURACY)
    if not ok:
        ok, c = cv2.findChessboardCorners(gray, board, flags=cv2.CALIB_CB_ADAPTIVE_THRESH
                                          | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1),
                                 (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-3))
    return (c.reshape(-1, 2).astype(np.float64) if ok else None), gray.shape[::-1]


def kb_project(obj, rvec, tvec, K, k4):
    """物體點 -> 像素 (OpenCV 慣例), Kannala-Brandt。跟 camera_model.EnvCamera.project 同一個式子。"""
    import cv2
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))
    Pc = obj @ R.T + np.asarray(tvec, dtype=np.float64).reshape(1, 3)
    a, b = Pc[:, 0] / Pc[:, 2], Pc[:, 1] / Pc[:, 2]
    r = np.hypot(a, b)
    th = np.arctan(r)
    t2 = th * th
    k1, k2, k3, k4_ = k4
    thd = th * (1 + k1 * t2 + k2 * t2 ** 2 + k3 * t2 ** 3 + k4_ * t2 ** 4)
    s = np.where(r > 1e-12, thd / np.maximum(r, 1e-12), 1.0)
    return np.stack([K[0, 0] * a * s + K[0, 2], K[1, 1] * b * s + K[1, 2]], axis=1)


def fit_kb_from_standard(K, D, size, step=12, r_max=None):
    """在整個畫面的格點上, 把一般模型 (K, D) 換算成 Kannala-Brandt 的 k1..k4。

    像素 -> 去畸變 (一般模型) -> θ = atan(r); 像素 -> 正規化 -> θd = |(x, y)|。
    θd - θ = k1 θ^3 + k2 θ^5 + k3 θ^7 + k4 θ^9 是 k 的線性式。
    回傳 (k, 換算誤差 px 的 RMS, 最大值) —— 誤差包含切向畸變表示不了的那部分。

    只用「有資料的範圍」: r_max = 角點離主點最遠的正規化半徑 (一般模型的多項式在沒拍到的角落會
    外插爆掉, 2026-12-02 合成測試: 不限制時角落差 200 px), 而且只留「去畸變再畸變回來 < 0.05 px」的點
    (undistortPoints 是疊代解, 畸變大的地方可能沒收斂)。
    """
    import cv2
    W, H = size
    us, vs = np.meshgrid(np.arange(0, W, step, dtype=np.float64),
                         np.arange(0, H, step, dtype=np.float64))
    pix = np.stack([us.ravel(), vs.ravel()], axis=1)
    xd = (pix[:, 0] - K[0, 2]) / K[0, 0]
    yd = (pix[:, 1] - K[1, 2]) / K[1, 1]
    thd = np.hypot(xd, yd)
    keep = np.ones(len(pix), bool) if r_max is None else thd <= r_max
    pix, xd, yd, thd = pix[keep], xd[keep], yd[keep], thd[keep]
    und = cv2.undistortPointsIter(pix.reshape(-1, 1, 2), K, D, None, None,
                                  (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-10)
                                  ).reshape(-1, 2)
    back, _ = cv2.projectPoints(np.hstack([und, np.ones((len(und), 1))]), np.zeros(3), np.zeros(3), K, D)
    ok = np.linalg.norm(back.reshape(-1, 2) - pix, axis=1) < 0.05
    pix, und, thd = pix[ok], und[ok], thd[ok]
    r = np.hypot(und[:, 0], und[:, 1])
    th = np.arctan(r)
    m = th > 1e-4
    A = np.stack([th[m] ** 3, th[m] ** 5, th[m] ** 7, th[m] ** 9], axis=1)
    k, *_ = np.linalg.lstsq(A, thd[m] - th[m], rcond=None)
    # 換算誤差: 去畸變的點用 KB 投影回去, 跟原本的像素比
    t2 = th * th
    thd_kb = th * (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)
    s = np.where(r > 1e-12, thd_kb / np.maximum(r, 1e-12), 1.0)
    rep = np.stack([K[0, 0] * und[:, 0] * s + K[0, 2], K[1, 1] * und[:, 1] * s + K[1, 2]], axis=1)
    e = np.linalg.norm(rep - pix, axis=1)
    return k, float(np.sqrt(np.mean(e ** 2))), float(e.max())


def coverage(imgpts, size, n=4):
    W, H = size
    hit = np.zeros((n, n), dtype=bool)
    for c in imgpts:
        ix = np.clip((c[:, 0] / W * n).astype(int), 0, n - 1)
        iy = np.clip((c[:, 1] / H * n).astype(int), 0, n - 1)
        hit[iy, ix] = True
    return hit


def calibrate(objpts, imgpts, size, log=print):
    """-> dict(K, k4, rms, method, std_rms, kb_fit_rms, kb_fit_max, per_image, fisheye_rms)"""
    import cv2
    rms, K, D, rv, tv = cv2.calibrateCamera(
        [o.astype(np.float32) for o in objpts], [i.astype(np.float32) for i in imgpts],
        size, None, None)
    per = []
    for o, i, r, t in zip(objpts, imgpts, rv, tv):
        p, _ = cv2.projectPoints(o, r, t, K, D)
        per.append(float(np.sqrt(np.mean(np.sum((p.reshape(-1, 2) - i) ** 2, axis=1)))))
    allpts = np.concatenate(imgpts)
    r_max = 1.05 * float(np.max(np.hypot((allpts[:, 0] - K[0, 2]) / K[0, 0],
                                         (allpts[:, 1] - K[1, 2]) / K[1, 1])))
    k_fit, fit_rms, fit_max = fit_kb_from_standard(K, D, size, r_max=r_max)
    e = np.concatenate([kb_project(o, r, t, K, k_fit) - i
                        for o, i, r, t in zip(objpts, imgpts, rv, tv)])
    kb_rms = float(np.sqrt(np.mean(np.sum(e ** 2, axis=1))))
    best = dict(K=K, k4=k_fit, rms=kb_rms, method='standard->KB')
    log(f'  一般模型 (k1 k2 p1 p2 k3) 重投影 RMS {rms:.3f} px, D = {np.round(D.ravel(), 5).tolist()}')
    log(f'  換算成 KB k1..k4: 有資料的範圍內換算誤差 RMS {fit_rms:.3f} / 最大 {fit_max:.3f} px; '
        f'用它投影角點 RMS {kb_rms:.3f} px')
    fe_rms = None
    try:
        obj_f = [o.reshape(-1, 1, 3).astype(np.float64) for o in objpts]
        img_f = [i.reshape(-1, 1, 2).astype(np.float64) for i in imgpts]
        flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW)
        fe_rms, Kf, Df, rvf, tvf = cv2.fisheye.calibrate(
            obj_f, img_f, size, K.copy(), np.zeros((4, 1)), flags=flags,
            criteria=(cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 100, 1e-8))
        e = np.concatenate([kb_project(o, r, t, Kf, Df.ravel()) - i
                            for o, i, r, t in zip(objpts, imgpts, rvf, tvf)])
        fe_rms = float(np.sqrt(np.mean(np.sum(e ** 2, axis=1))))
        log(f'  cv2.fisheye.calibrate 直接校正: 角點 RMS {fe_rms:.3f} px')
        if fe_rms < kb_rms:
            best = dict(K=Kf, k4=Df.ravel(), rms=fe_rms, method='fisheye')
    except cv2.error as ex:
        log(f'  cv2.fisheye.calibrate 失敗 ({str(ex).splitlines()[-1][:80]}), 用換算的結果')
    best.update(std_rms=float(rms), kb_fit_rms=fit_rms, kb_fit_max=fit_max, per_image=per,
                fisheye_rms=fe_rms, std_D=D.ravel())
    return best


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('images', nargs='+', help='影像檔或資料夾 (可以用萬用字元)')
    ap.add_argument('--name', required=True)
    ap.add_argument('--board', default='9x6', help='內角點 列x行, 例如 9x6')
    ap.add_argument('--square', type=float, required=True, help='一格邊長 (m)')
    ap.add_argument('--cameras', default=envcam_yaml.default_cameras_path())
    ap.add_argument('--write', action='store_true', help='寫進 --cameras (不給就只印結果)')
    ap.add_argument('--out-dir', default='', help='存去畸變的預覽圖 (預設 = 第一張影像的資料夾)')
    a = ap.parse_args(argv)
    import cv2

    files = []
    for p in a.images:
        if os.path.isdir(p):
            files += sorted(glob.glob(os.path.join(p, '*.png')) + glob.glob(os.path.join(p, '*.jpg')))
        else:
            files += sorted(glob.glob(p))
    cols, rows = (int(v) for v in a.board.lower().split('x'))
    board = (cols, rows)
    objp = np.zeros((cols * rows, 3), np.float64)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * a.square

    objpts, imgpts, used, size = [], [], [], None
    for f in files:
        c, sz = find_corners(f, board)
        if c is None:
            print(f'  找不到角點: {os.path.basename(f)}')
            continue
        if size is not None and sz != size:
            print(f'  解析度不一樣, 跳過: {os.path.basename(f)} {sz} != {size}')
            continue
        size = sz
        objpts.append(objp.copy())
        imgpts.append(c)
        used.append(f)
    print(f'{len(used)} / {len(files)} 張找到角點, 解析度 {size}')
    if len(used) < 8:
        print('少於 8 張, 不校正。多拍幾張 (四個角落、傾斜)。')
        return 1

    res = calibrate(objpts, imgpts, size)
    # 去掉離群的照片 (模糊 / 角點認錯) 再校正一次
    per = np.array(res['per_image'])
    bad = per > max(3.0 * np.median(per), 1.0)
    if bad.any() and (~bad).sum() >= 8:
        for f, e in zip(used, per):
            if e > max(3.0 * np.median(per), 1.0):
                print(f'  去掉離群照片 {os.path.basename(f)} (誤差 {e:.2f} px)')
        objpts = [o for o, b in zip(objpts, bad) if not b]
        imgpts = [i for i, b in zip(imgpts, bad) if not b]
        used = [u for u, b in zip(used, bad) if not b]
        print('重新校正:')
        res = calibrate(objpts, imgpts, size)

    K, k4 = res['K'], res['k4']
    hit = coverage(imgpts, size)
    print(f'\n結果 ({res["method"]}): fx {K[0, 0]:.2f}  fy {K[1, 1]:.2f}  '
          f'cx {K[0, 2] + 0.5:.2f}  cy {K[1, 2] + 0.5:.2f} (已 +0.5 換成像素左緣慣例)')
    print(f'  fisheye_k = {np.round(k4, 6).tolist()}   角點重投影 RMS {res["rms"]:.3f} px')
    print(f'  水平視角 ≈ {2 * math.degrees(math.atan(size[0] / 2 / K[0, 0])):.0f}° (針孔近似)')
    print('  畫面 4x4 區塊有沒有拍到角點 (# = 有):')
    for row in hit:
        print('    ' + ' '.join('#' if h else '.' for h in row))
    warn = []
    if res['rms'] > 0.8:
        warn.append(f'重投影 RMS {res["rms"]:.2f} px 偏大 (正常 < 0.5): 照片模糊? 棋盤格不平? --square 對嗎?')
    if hit.sum() < 12:
        warn.append('角落 / 邊緣拍得不夠, 那裡的畸變是外插的 —— 補拍四個角落')
    if res['kb_fit_max'] > 1.0 and res['method'] != 'fisheye':
        warn.append(f'KB 換算最大差 {res["kb_fit_max"]:.2f} px (切向畸變大?)')
    for w in warn:
        print('  !! ' + w)

    # 去畸變預覽 (直線應該是直的)
    out_dir = a.out_dir or os.path.dirname(os.path.abspath(used[0]))
    img = cv2.imread(used[0])
    Knew = K.copy()
    m1, m2 = cv2.fisheye.initUndistortRectifyMap(K, np.asarray(k4).reshape(4, 1), np.eye(3),
                                                 Knew, size, cv2.CV_16SC2)
    und = cv2.remap(img, m1, m2, cv2.INTER_LINEAR)
    pv = os.path.join(out_dir, f'{a.name}_undistorted.jpg')
    cv2.imwrite(pv, np.hstack([img, und]))
    print(f'  去畸變預覽 (左原圖 / 右去畸變, 直線要變直): {pv}')

    if a.write:
        cfg = envcam_yaml.load(a.cameras)
        W, H = cfg.get('width'), cfg.get('height')
        if (W, H) != tuple(size):
            print(f'!! 照片解析度 {size} 跟 {a.cameras} 的 {W}x{H} 不一樣 —— 沒有寫入。'
                  '樹莓派要用同一個解析度 (--width/--height) 拍校正照片和跑偵測。')
            return 1
        c = envcam_yaml.find_cam(cfg, a.name)
        c['fx'], c['fy'] = round(float(K[0, 0]), 4), round(float(K[1, 1]), 4)
        c['cx'], c['cy'] = round(float(K[0, 2]) + 0.5, 4), round(float(K[1, 2]) + 0.5, 4)
        c['fisheye_k'] = [round(float(v), 8) for v in k4]
        cal = dict(c.get('calib') or {})
        cal.pop('status', None)               # 'template_from_isaac' -> 已經校正過了
        cal.update(intr_rms_px=round(res['rms'], 3), intr_images=len(used),
                   intr_method=res['method'], intr_date=envcam_yaml.stamp())
        c['calib'] = cal
        envcam_yaml.save(a.cameras, cfg)
        print(f'寫進 {a.cameras} 的 {a.name}。外參 (rvec/tvec) 要在裝上天花板之後用 calib_extrinsics.py 做;'
              ' 內參改了外參也要重做。')
    else:
        print('(沒有 --write, 沒寫入)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
