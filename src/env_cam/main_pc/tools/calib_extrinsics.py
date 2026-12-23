#!/usr/bin/env python3
"""相機外參 (裝在天花板之後) -> env_cameras_real.yaml 的 rvec tvec。

    python3 tools/calib_extrinsics.py --clicks car_run_data/env_cam/clicks --markers car_run_data/env_cam/markers_map.csv --write

輸入:
  * car_run_data/env_cam/clicks/<相機>.json   tools/click_markers.py 點出來的「標記點編號 -> 像素」
  * markers_map.csv            標記點在地圖座標的位置 (tools/markers_to_map.py 的輸出)
  * env_cameras_real.yaml      這台相機的內參 (先做 calib_intrinsics.py)

做法: 像素用內參去畸變 -> solvePnP (RANSAC 擋掉點錯的) -> LM 細修。
**檢查用的是 car_loc_multicam 的 camera_model.py** (融合節點用的同一份程式): 把寫出去的 rvec/tvec
讀回來投影標記點, 跟點的像素比。這個數字小, 融合那邊就一定對得上 (慣例不會錯)。

每台會存一張 <相機>_check.jpg: 紅 = 你點的, 綠 = 投影回去的, 青色 = 地上每 0.5 m 的格線,
黃 = 其他標記點的投影。格線要貼著地上的磁磚縫 / 牆角走。
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import envcam_yaml  # noqa: E402
from markers_io import read_markers  # noqa: E402

envcam_yaml.ensure_import_path()


def undistort_norm(pix_cont, c):
    """連續像素 (N, 2) -> 去畸變的正規化座標 (N, 2)。c = yaml 的相機 dict。"""
    import cv2
    K = np.array([[c['fx'], 0, c['cx'] - 0.5], [0, c.get('fy', c['fx']), c['cy'] - 0.5], [0, 0, 1.0]])
    p = np.asarray(pix_cont, float) - 0.5
    if c.get('fisheye_k'):
        D = np.asarray(c['fisheye_k'], float).reshape(4, 1)
        return cv2.fisheye.undistortPoints(p.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    return np.stack([(p[:, 0] - K[0, 2]) / K[0, 0], (p[:, 1] - K[1, 2]) / K[1, 1]], axis=1)


def solve(obj, pix, c, ransac_px=8.0):
    """-> (rvec, tvec, inlier mask)"""
    import cv2
    norm = undistort_norm(pix, c).astype(np.float64)
    obj = np.asarray(obj, np.float64)
    planar = np.ptp(obj[:, 2]) < 1e-6
    flags = cv2.SOLVEPNP_IPPE if planar else cv2.SOLVEPNP_SQPNP
    thr = ransac_px / float(c['fx'])
    ok, rvec, tvec, inl = cv2.solvePnPRansac(obj, norm, np.eye(3), None, flags=flags,
                                             reprojectionError=thr, iterationsCount=2000,
                                             confidence=0.999)
    if not ok or inl is None or len(inl) < 4:
        ok, rvec, tvec = cv2.solvePnP(obj, norm, np.eye(3), None, flags=flags)
        inl = np.arange(len(obj)).reshape(-1, 1)
        if not ok:
            raise RuntimeError('solvePnP 失敗')
    mask = np.zeros(len(obj), bool)
    mask[inl.ravel()] = True
    rvec, tvec = cv2.solvePnPRefineLM(obj[mask], norm[mask], np.eye(3), None, rvec, tvec)
    return rvec.ravel(), tvec.ravel(), mask


def make_cam(c, defaults, rvec, tvec):
    from car_loc_multicam.camera_model import EnvCamera
    d = {k: v for k, v in c.items() if k not in ('position', 'usd_quat_wxyz', 'usd_rotate_zx_deg')}
    d['rvec'], d['tvec'] = list(map(float, rvec)), list(map(float, tvec))
    return EnvCamera.from_dict(d, defaults)


def project(cam, P):
    from car_loc_multicam.camera_model import Z_MIN
    P = np.atleast_2d(np.asarray(P, float))
    Pc = cam.to_cam(P)
    ok = Pc[:, 2] > Z_MIN
    uv = np.full((len(P), 2), np.nan)
    if ok.any():
        uv[ok] = cam.project(Pc[ok])
    return uv


def draw_check(path_img, out, cam, ids, pix, uv, mask, markers, grid=0.5):
    import cv2
    img = cv2.imread(path_img)
    if img is None:
        return
    H, W = img.shape[:2]
    # 地上的格線
    xs = [p[0] for p in markers.values()]
    ys = [p[1] for p in markers.values()]
    x0, x1 = math.floor(min(xs) - 2), math.ceil(max(xs) + 2)
    y0, y1 = math.floor(min(ys) - 2), math.ceil(max(ys) + 2)
    for gx in np.arange(x0, x1 + 1e-9, grid):
        line = project(cam, [[gx, y, 0.0] for y in np.linspace(y0, y1, 80)])
        _polyline(img, line, (255, 255, 0), W, H)
    for gy in np.arange(y0, y1 + 1e-9, grid):
        line = project(cam, [[x, gy, 0.0] for x in np.linspace(x0, x1, 80)])
        _polyline(img, line, (255, 255, 0), W, H)
    # 其他標記點
    for k, p in markers.items():
        if k in ids:
            continue
        q = project(cam, [p])[0]
        if np.all(np.isfinite(q)) and -20 < q[0] < W + 20 and -20 < q[1] < H + 20:
            cv2.circle(img, (int(q[0]), int(q[1])), 5, (0, 255, 255), 1)
            cv2.putText(img, k, (int(q[0]) + 6, int(q[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 255), 1)
    for k, p, q, m in zip(ids, pix, uv, mask):
        cv2.drawMarker(img, (int(p[0]), int(p[1])), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
        if np.all(np.isfinite(q)):
            cv2.circle(img, (int(q[0]), int(q[1])), 7, (0, 255, 0) if m else (0, 128, 255), 2)
        cv2.putText(img, k, (int(p[0]) + 8, int(p[1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 0, 255), 2)
    cv2.imwrite(out, img)


def _polyline(img, uv, color, W, H):
    import cv2
    good = np.all(np.isfinite(uv), axis=1) & (uv[:, 0] > -W) & (uv[:, 0] < 2 * W) \
        & (uv[:, 1] > -H) & (uv[:, 1] < 2 * H)
    pts = uv[good].astype(np.int32)
    if len(pts) >= 2:
        cv2.polylines(img, [pts.reshape(-1, 1, 2)], False, color, 1, cv2.LINE_AA)


def describe(cam):
    """相機中心、俯角、朝向、畫面四角打到地上的位置 (健全性檢查)。"""
    C = cam.center
    fwd = cam.R_cw.T @ np.array([0, 0, 1.0])
    pitch = math.degrees(math.asin(-fwd[2]))
    head = math.degrees(math.atan2(fwd[1], fwd[0]))
    corners = []
    for u, v in ((0, 0), (cam.width, 0), (cam.width, cam.height), (0, cam.height)):
        g = cam.ground_point(u, v, 0.0)
        corners.append('天空' if g is None else f'({g[0]:.1f},{g[1]:.1f})')
    return (f'相機位置 ({C[0]:.3f}, {C[1]:.3f}, {C[2]:.3f}) m, 光軸往下 {pitch:.1f}°, 朝向 {head:.1f}°; '
            f'畫面四角打到地上: {" ".join(corners)}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--clicks', required=True, help='click_markers.py 的資料夾 (或一個 json)')
    ap.add_argument('--markers', required=True, help='地圖座標的標記點 CSV')
    ap.add_argument('--cameras', default=envcam_yaml.default_cameras_path())
    ap.add_argument('--names', default='', help='只做這幾台 (逗號分隔)')
    ap.add_argument('--ransac-px', type=float, default=8.0)
    ap.add_argument('--min-points', type=int, default=6)
    ap.add_argument('--write', action='store_true')
    a = ap.parse_args(argv)

    cfg = envcam_yaml.load(a.cameras)
    defaults = {k: v for k, v in cfg.items() if k != 'cameras'}
    markers = read_markers(a.markers)
    files = ([a.clicks] if a.clicks.endswith('.json')
             else sorted(glob.glob(os.path.join(a.clicks, '*.json'))))
    only = {s for s in a.names.split(',') if s}
    changed = 0
    summary = []
    for f in files:
        with open(f, encoding='utf-8') as fh:
            d = json.load(fh)
        name = d.get('cam') or os.path.splitext(os.path.basename(f))[0]
        if only and name not in only:
            continue
        try:
            c = envcam_yaml.find_cam(cfg, name, create=False)
        except KeyError:
            print(f'{name}: 不在 {a.cameras}, 跳過')
            continue
        if 'fx' not in c or 'calib' not in c or 'intr_rms_px' not in (c.get('calib') or {}):
            print(f'!! {name}: 內參看起來還沒校正 (沒有 calib.intr_rms_px) —— 先跑 calib_intrinsics.py。'
                  '現在用 yaml 裡的值繼續。')
        pts = d.get('points', {})
        ids = [k for k in pts if k in markers]
        unk = [k for k in pts if k not in markers]
        if unk:
            print(f'!! {name}: 這些編號不在標記點檔: {unk}')
        if len(ids) < a.min_points:
            print(f'{name}: 只有 {len(ids)} 個點 (至少 {a.min_points}), 跳過')
            continue
        obj = np.array([markers[k] for k in ids])
        pix = np.array([pts[k] for k in ids], float)
        rvec, tvec, mask = solve(obj, pix, c, a.ransac_px)
        cam = make_cam(c, defaults, rvec, tvec)
        uv = project(cam, obj)
        err = np.linalg.norm(uv - pix, axis=1)
        rms = float(np.sqrt(np.mean(err[mask] ** 2)))
        print(f'\n{name}: {mask.sum()}/{len(ids)} 點採用, 重投影 RMS {rms:.2f} px, 最大 {err[mask].max():.2f} px')
        for k, e, m in zip(ids, err, mask):
            if not m or e > 3.0:
                print(f'   點 {k}: {e:.1f} px' + ('  (被 RANSAC 擋掉: 點錯? 編號錯?)' if not m else '  (偏大)'))
        print('   ' + describe(cam))
        dist = np.linalg.norm(obj - cam.center, axis=1)
        mmpp = 1000 * dist.mean() / c['fx']
        print(f'   標記點平均距離 {dist.mean():.1f} m -> 約 {mmpp:.1f} mm/px; RMS 相當於地上 ~{rms * mmpp:.0f} mm')
        out_img = os.path.join(os.path.dirname(f), f'{name}_check.jpg')
        if d.get('image') and os.path.exists(d['image']):
            draw_check(d['image'], out_img, cam, ids, pix, uv, mask, markers)
            print(f'   檢查圖: {out_img}')
        warn = []
        if rms > 3.0:
            warn.append('RMS > 3 px: 點不準、標記點座標錯, 或內參不對')
        if not 1.5 < cam.center[2] < 4.5:
            warn.append(f'相機高度 {cam.center[2]:.2f} m 不合理 (天花板 ~2.75 m): 標記點座標或編號錯了?')
        if mask.sum() < 8:
            warn.append('點少於 8 個, 畫面邊緣的外參比較沒把握 —— 標記點最好分散在整個畫面')
        for w in warn:
            print('   !! ' + w)
        summary.append((name, rms, int(mask.sum())))
        if a.write:
            for k in ('position', 'usd_quat_wxyz', 'usd_rotate_zx_deg'):
                c.pop(k, None)
            c['rvec'] = [round(float(v), 8) for v in rvec]
            c['tvec'] = [round(float(v), 6) for v in tvec]
            cal = dict(c.get('calib') or {})
            cal.pop('status', None)           # 'template_from_isaac' -> 已經校正過了
            cal.update(extr_rms_px=round(rms, 2), extr_points=int(mask.sum()),
                       extr_date=envcam_yaml.stamp())
            c['calib'] = cal
            changed += 1
    if summary:
        print('\n總結: ' + ', '.join(f'{n} {r:.2f}px/{k}點' for n, r, k in summary))
    if a.write and changed:
        envcam_yaml.save(a.cameras, cfg)
        print(f'寫進 {a.cameras} ({changed} 台)。接下來 setup/pis.sh deploy && setup/pis.sh car-sync')
    elif not a.write:
        print('(沒有 --write, 沒寫入)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
