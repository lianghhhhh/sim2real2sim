#!/usr/bin/env python3
"""【主電腦】把 config/calibration/ 的正式校正 (camcalib 走一圈的結果) 寫進 env_cameras_real.yaml。

calibration/ 是 8 台相機內外參的正本 (別人的 camcalib 工具寫的, 見 calibration/README.md),
但它的世界座標是「骨架區中心的地面, +X 朝窗戶」, 不是融合 / Nav2 用的 LiDAR 地圖 (map) 座標。
這支程式讀 calibration/current.json 指的版本, 換到地圖座標, 寫成 yaml 的 fx fy cx cy fisheye_k rvec tvec。
只要 numpy + yaml (不用 docker)。

    # 1) 還不知道地圖 <-> 校正座標的關係: 先照校正座標寫 (calib.status = template_world_frame,
    #    樹莓派不做 ROI、bridge 會警告; 內參已經是新的)
    python3 src/env_cam/main_pc/tools/calib_import.py --write

    # 2) 車停在幾個已知校正座標的點上量地圖位置 (env_cam_capture_pose), 用它們算轉換
    python3 src/env_cam/main_pc/tools/calib_import.py \\
        --world car_run_data/env_cam/markers_world.csv --car car_run_data/env_cam/markers_car.csv --write

    # 或直接給「校正座標原點與 +X」在地圖裡的位姿 (x y yaw_deg)
    python3 src/env_cam/main_pc/tools/calib_import.py --map-from-world 1.20 -0.35 90.5 --write

像素慣例: calibration/ 與 car_loc_multicam.camera_model 都是「左緣 = 0」的連續座標, 所以 cx cy 直接抄。
內參用外參檔 (cam_XX.json) 裡的: 走一圈時跟外參一起微調過的 f、cx、cy (畸變係數不變)。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import envcam_yaml  # noqa: E402

WORLD_STATUS = 'template_world_frame'      # 'template' 開頭: 樹莓派不做 ROI、bridge 警告 (見 pi_main / bridge_node)


def rot_to_rvec(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    th = math.acos(c)
    if th < 1e-12:
        return np.zeros(3)
    if math.pi - th < 1e-6:                 # 180°: 從 R + I 取軸
        k = int(np.argmax(np.diag(R)))
        v = (R + np.eye(3))[:, k]
        return v / np.linalg.norm(v) * th
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return w / (2 * math.sin(th)) * th


def rvec_to_rot(r):
    r = np.asarray(r, float)
    th = np.linalg.norm(r)
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * Kx + (1 - math.cos(th)) * Kx @ Kx


def rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def fit_from_points(world_csv, car_csv):
    """-> (yaw_deg, (tx, ty)): X_map = Rz(yaw) X_world + t"""
    from markers_io import read_markers
    from markers_to_map import fit_rigid_2d, read_car_csv
    world, car = read_markers(world_csv), read_car_csv(car_csv)
    ids = [k for k in car if k in world]
    if len(ids) < 2:
        sys.exit(f'配對的點只有 {len(ids)} 個 ({car_csv} 與 {world_csv} 的編號要一樣), 至少 2 個、建議 4 個以上')
    A = np.array([world[k][:2] for k in ids])
    B = np.array([car[k][:2] for k in ids])
    R, t, _ = fit_rigid_2d(A, B)
    _, _, s = fit_rigid_2d(A, B, scale=True)
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    res = B - (A @ R.T + t)
    e = np.linalg.norm(res, axis=1)
    print(f'校正座標 -> 地圖: 旋轉 {yaw:+.3f}°, 平移 ({t[0]:+.4f}, {t[1]:+.4f}) m, {len(ids)} 點')
    print('  點    殘差 (mm)           車頭 - 旋轉 (°)')
    for k, r_, ei in zip(ids, res, e):
        hd = (car[k][2] - yaw + 180) % 360 - 180
        print(f'  {k:>4}  {ei * 1e3:6.1f} ({r_[0] * 1e3:+4.0f}, {r_[1] * 1e3:+4.0f})   {hd:+7.2f}'
              + ('  <- 偏大' if ei > 0.02 else ''))
    print(f'  殘差 RMS {np.sqrt(np.mean(e ** 2)) * 1e3:.1f} mm; 允許縮放時最佳比例 {s:.5f}')
    if len(ids) == 2:
        print('  !! 只有 2 點: 殘差一定是 0, 看不出誤差 —— 多停幾點')
    if abs(s - 1) > 0.003 and len(ids) >= 3:
        print('  !! 比例偏離 1 超過 0.3%: 點的校正座標或車停的位置有系統誤差')
    return yaw, (float(t[0]), float(t[1])), float(np.sqrt(np.mean(e ** 2)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument('--calib', default=os.path.abspath(os.path.join(here, '..', '..', 'config', 'calibration')),
                    help='calibration/ 資料夾 (讀 current.json)')
    ap.add_argument('--cameras', default=envcam_yaml.default_cameras_path())
    ap.add_argument('--map-from-world', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'),
                    help='校正座標的原點與 +X 在地圖裡的位姿')
    ap.add_argument('--world', default='', help='標記點的校正座標 CSV (id,x,y[,z])')
    ap.add_argument('--car', default='', help='env_cam_capture_pose 的輸出 (同一批編號的地圖位置)')
    ap.add_argument('--write', action='store_true', help='寫進 --cameras (沒給只印出來)')
    a = ap.parse_args(argv)

    cur = json.load(open(os.path.join(a.calib, 'current.json'), encoding='utf-8'))
    summ = json.load(open(os.path.join(a.calib, cur['dir'], 'summary.json'), encoding='utf-8'))
    ver = cur['version']
    print(f'校正版本 {ver} ({cur["published_at"]}, {cur["source"]}): grade {summ.get("grade")}, '
          f'預測誤差 {summ.get("pred_mm", float("nan")):.2f} mm, 警告 {summ.get("warnings") or "無"}')
    if summ.get('grade') != 'ok' or summ.get('warnings'):
        print('!! 這一版的品質不是 ok 或有警告 —— 先問做校正的人')

    fit_rms = None
    if a.world or a.car:
        if not (a.world and a.car):
            sys.exit('--world 與 --car 要一起給')
        yaw, (tx, ty), fit_rms = fit_from_points(a.world, a.car)
    elif a.map_from_world:
        tx, ty, yaw = a.map_from_world
    else:
        tx = ty = yaw = None
    in_map = yaw is not None
    if in_map:
        A = rz(yaw)                          # X_map = A X_world + p
        p = np.array([tx, ty, 0.0])
        print(f'套用 X_map = Rz({yaw:+.3f}°) X_world + ({tx:+.4f}, {ty:+.4f}, 0)')
    else:
        A, p = np.eye(3), np.zeros(3)
        print('沒給地圖轉換: 照「校正座標」寫, calib.status = ' + WORLD_STATUS
              + ' (融合會跟 LiDAR 各說各話, 樹莓派不做 ROI)')

    cfg = envcam_yaml.load(a.cameras)
    by_id = {}
    for c in cfg.get('cameras', []):
        n = c.get('name', '')
        if n.startswith('cam') and n[3:].isdigit():
            by_id[int(n[3:])] = c
    W, H = cfg.get('width'), cfg.get('height')
    for cid_s, info in sorted(cur['cameras'].items(), key=lambda kv: int(kv[0])):
        cid = int(cid_s)
        d = json.load(open(os.path.join(a.calib, info['file']), encoding='utf-8'))
        if d['distortion_model'] != 'equidistant':
            sys.exit(f'cam{cid}: distortion_model = {d["distortion_model"]} (只認 equidistant)')
        if (d['width'], d['height']) != (W, H):
            sys.exit(f'cam{cid}: 影像 {d["width"]}x{d["height"]} 跟 yaml 的 {W}x{H} 不一樣')
        c = by_id.get(cid)
        if c is None:
            print(f'!! cam{cid} 不在 {a.cameras}, 跳過')
            continue
        K = np.array(d['camera_matrix'], float)
        E = np.array(d['extrinsic_matrix'], float)
        R_w, t_w = E[:3, :3], E[:3, 3]
        R_m = R_w @ A.T                      # x_cam = R_w (A^T (X_map - p)) + t_w
        t_m = t_w - R_m @ p
        rvec = rot_to_rvec(R_m)
        assert np.abs(rvec_to_rot(rvec) - R_m).max() < 1e-9
        C = -R_m.T @ t_m
        old_c = c.get('position')
        if 'rvec' in c:
            old_c = list(-rvec_to_rot(c['rvec']).T @ np.asarray(c['tvec'], float))
        intr_file = summ.get('cameras', {}).get(cid_s, {}).get('intrinsics_file', '')
        intr_rms = None
        if intr_file and os.path.exists(os.path.join(a.calib, intr_file)):
            ij = json.load(open(os.path.join(a.calib, intr_file), encoding='utf-8'))
            ic = ij.get('intrinsics_calibration')
            if isinstance(ic, str):
                import ast
                try:
                    ic = ast.literal_eval(ic)
                except (ValueError, SyntaxError):
                    ic = {}
            intr_rms = (ic or {}).get('rms_px')
        row = next((r for r in summ.get('table', []) if r.get('camera_id') == cid), {})
        print(f'  {c["name"]}: 位置 ({C[0]:+.3f}, {C[1]:+.3f}, {C[2]:.3f}) m'
              + (f'  (原本 {old_c[0]:+.2f}, {old_c[1]:+.2f}, {old_c[2]:.2f})' if old_c is not None else '')
              + f'  fx {K[0, 0]:.2f} cx {K[0, 2]:.2f} cy {K[1, 2]:.2f}'
              + (f'  loo {row["loo_px"]:.2f} px' if row.get('loo_px') is not None else ''))

        for k in ('position', 'usd_quat_wxyz', 'usd_rotate_zx_deg'):
            c.pop(k, None)
        c['fx'], c['fy'] = round(float(K[0, 0]), 4), round(float(K[1, 1]), 4)
        c['cx'], c['cy'] = round(float(K[0, 2]), 4), round(float(K[1, 2]), 4)
        c['fisheye_k'] = [float(f'{v:.8g}') for v in d['distortion']]
        c['rvec'] = [round(float(v), 8) for v in rvec]
        c['tvec'] = [round(float(v), 6) for v in t_m]
        cal = {}
        if not in_map:
            cal['status'] = WORLD_STATUS
        cal.update(src=f'calibration/{info["file"]}', version=ver, serial=info.get('serial', ''),
                   world='map' if in_map else 'calib_rh_zup_m_v1')
        if in_map:
            cal['map_from_world'] = [round(tx, 4), round(ty, 4), round(yaw, 4)]
            if fit_rms is not None:
                cal['map_fit_rms_mm'] = round(fit_rms * 1e3, 1)
        if summ.get('pred_mm') is not None:
            cal['pred_mm'] = round(float(summ['pred_mm']), 2)
        if row.get('loo_px') is not None:
            cal['loo_px'] = round(float(row['loo_px']), 3)
        if intr_rms is not None:
            cal['intr_rms_px'] = round(float(intr_rms), 3)
        if intr_file:
            cal['intr_src'] = f'calibration/{intr_file}'
        cal['date'] = envcam_yaml.stamp()
        c['calib'] = cal

    if a.write:
        envcam_yaml.save(a.cameras, cfg)
        print(f'寫進 {a.cameras}。接下來: setup/pis.sh deploy && setup/pis.sh car-sync, 再 commit')
    else:
        print('(沒有 --write, 沒寫入)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
