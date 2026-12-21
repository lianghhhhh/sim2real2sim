#!/usr/bin/env python3
"""【樹莓派】主程式: 拍照 -> (ROI) YOLO -> 框用 UDP 送給車上的轉接節點。不需要 ROS。

    樹莓派 (每台一顆相機)                                   車上電腦
    picamera2 ─> 曝光時刻 (對到主電腦的時間) ─> ROI ─> YOLO ─UDP─> env_cam_bridge ─> /env_cam_i/car_bbox
                                       ^                       │               ─> 融合
                                       └────── 融合的位置 ─UDP──┘  (/fusion_loc/odom, 20 Hz)

常用的跑法 (平常不用直接打這些: ~/env_cam/env_cam.sh start <模式> 會帶好參數, 見 pi/README.md):

    # 正式: 偵測 + 送框
    python3 -m env_cam_pi.pi_main --name cam0 --bridge 192.168.1.50
    # 只開相機 + 預覽網頁 (對焦、拍校正照片), 不跑 YOLO
    python3 -m env_cam_pi.pi_main --name cam0 --no-detect
    # 錄訓練資料 (每秒 2 張全解析度 JPEG), 同時照常送框
    python3 -m env_cam_pi.pi_main --name cam0 --bridge ... --record ~/env_cam/records
    # 設備到之前, 在筆電上用 webcam 測流程 / 在 Isaac 上演練 (ROS 影像)
    python3 -m env_cam_pi.pi_main --name cam0 --source opencv:0 --bridge 127.0.0.1
    python3 -m env_cam_pi.pi_main --name env_cam_0 --source ros:/env_cam_0/rgb \\
        --cameras .../car_loc_multicam/config/env_cameras.yaml --bridge 127.0.0.1
    (Isaac 演練用 main_pc/tools/sim_pis.sh 一次開 8 個)

每一幀都會送一則 (沒看到車也送空的), 融合節點靠它知道相機活著。
"""
from __future__ import annotations

import argparse
import os
import random
import select
import shutil
import signal
import socket
import sys
import time

from .common import config_dir, use_repo_packages
from .udp_protocol import DET_PORT, ODOM_PORT, decode, encode_det, parse_hostport


def build_parser():
    here = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    cfg = config_dir()
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--name', required=True, help='相機名字, 要跟 env_cameras_real.yaml 的 name 一樣')
    ap.add_argument('--cameras', default=os.path.join(cfg, 'env_cameras_real.yaml'))
    ap.add_argument('--car-model', default=os.path.join(cfg, 'car_model_real.yaml'))
    ap.add_argument('--model', default='', help='YOLO 模型 (.onnx 或 NCNN 資料夾); 空 = car_loc_camera 的 best.onnx')
    ap.add_argument('--backend', default='auto', choices=['auto', 'ort', 'ultralytics', 'blob'],
                    help='blob = 測試用 (最大的白色區塊當車, 不用模型)')
    ap.add_argument('--threads', type=int, default=4,
                    help='onnxruntime 的執行緒數。Pi 5 閒著時 4 最快 (YOLO26n 512 約 72 ms, 320 約 30 ms); '
                         '有別人的程式佔 CPU 時改 2 (2026-12-10 實測 512 133 ms, 4 會互搶變慢)')
    ap.add_argument('--spin', action='store_true',
                    help='讓 onnxruntime 的執行緒空轉等工作 (預設關: 有別的程式時會慢很多, 見 yolo_ort.py)')
    ap.add_argument('--imgsz', type=int, default=0,
                    help='YOLO 輸入大小; 0 = 照模型 (onnx 裡寫死的 512 / 320); ultralytics 後端 0 = 512')
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--class-id', type=int, default=-1)
    ap.add_argument('--no-detect', action='store_true', help='只開相機 + 預覽 (對焦 / 校正), 不跑 YOLO')
    # 相機
    ap.add_argument('--source', default='picamera2',
                    help='picamera2 | opencv:0 | video:檔案 | dir:資料夾 | ros:/topic')
    ap.add_argument('--fps', type=float, default=10.0,
                    help='相機幀率 = 處理頻率。設成 YOLO 跟得上的值, 影像才不會排隊變舊')
    ap.add_argument('--width', type=int, default=1456)
    ap.add_argument('--height', type=int, default=1088)
    ap.add_argument('--rotate', type=int, default=0, choices=[0, 180],
                    help='180 = 相機倒裝在天花板: 一拿到影像就轉 180 度, 之後 (預覽 / 存照 / 錄影 / ROI / YOLO)'
                         ' 全部用轉正的畫面。內參要在加了這個參數之後拍的照片上校正')
    ap.add_argument('--exposure-us', type=float, default=3000.0,
                    help='固定曝光 (µs); 0 = 自動。車會動, 曝光太長會糊 (1 m/s x 3 ms = 3 mm)')
    ap.add_argument('--gain', type=float, default=0.0, help='類比增益; 0 = 自動 (曝光固定時由增益補亮度)')
    ap.add_argument('--exposure-frac', type=float, default=-0.5,
                    help='SensorTimestamp 加幾倍曝光時間才是曝光中點 (見 common.sensor_to_realtime_ns)')
    # 網路
    ap.add_argument('--bridge', default='', help='車上轉接節點的 IP[:port] (空 = 不送)')
    ap.add_argument('--odom-port', type=int, default=ODOM_PORT, help='在這個 port 收融合的位置')
    # ROI (預設值跟 multicam_loc.yaml 的 multicam_detector 一樣 = Isaac 的車與模型;
    #      實體車與 real_car_v1_320.onnx 用 --roi-scale 8 --roi-min 320, 寫在 pis.conf 的 PI_EXTRA_ARGS)
    ap.add_argument('--no-roi', action='store_true')
    ap.add_argument('--roi-scale', type=float, default=18.0)
    ap.add_argument('--roi-min', type=int, default=512)
    ap.add_argument('--roi-timeout', type=float, default=0.5)
    ap.add_argument('--full-frame-period', type=float, default=1.0)
    ap.add_argument('--forward-deg', type=float, default=0.0)
    # 錄影 / 預覽
    ap.add_argument('--record', default='', help='錄全解析度 JPEG 到這個資料夾 (訓練 YOLO 用)')
    ap.add_argument('--record-hz', type=float, default=2.0)
    ap.add_argument('--record-when', default='car', choices=['car', 'all'],
                    help='car = 只錄看得到車 (偵測到或預測在畫面裡) 的幀, 另外隨機留 5%% 沒車的')
    ap.add_argument('--record-min-free-gb', type=float, default=1.0)
    ap.add_argument('--preview-port', type=int, default=8080, help='0 = 不開預覽網頁')
    ap.add_argument('--snap-dir', default=os.path.join(here, 'snaps'))
    ap.add_argument('--status-period', type=float, default=5.0)
    ap.add_argument('--max-frames', type=int, default=0, help='測試用: 處理這麼多幀就結束')
    return ap


def calib_status(path, name):
    """env_cameras_real.yaml 裡這台相機的 calib.status ('template_from_isaac' = 還沒校正; '' = 校正過)。"""
    try:
        import yaml
        with open(path) as f:
            cfg = yaml.safe_load(f) or {}
        for c in cfg.get('cameras') or []:
            if c.get('name') == name:
                return str((c.get('calib') or {}).get('status') or '')
    except Exception:  # noqa: BLE001  讀不到就當作校正過 (load_cameras 已經讀成功了)
        pass
    return ''


def log(msg):
    print(time.strftime('[%H:%M:%S] ') + msg, flush=True)


def main(argv=None):
    args = build_parser().parse_args(argv)
    use_repo_packages()
    from car_loc_multicam.camera_model import load_cameras
    from car_loc_multicam.car_model import CarModel
    from .roi import RoiDetector
    from .sources import frame_name, open_source
    from .yolo_ort import make_detector
    import cv2

    # ---- 相機的校正與車型 (沒有也能跑: 不做 ROI, 框照樣送) -------------------------
    cam = car = None
    if os.path.isfile(args.cameras):
        cams = {c.name: c for c in load_cameras(args.cameras)}
        cam = cams.get(args.name)
        if cam is None:
            log(f'警告: {args.cameras} 裡沒有 {args.name} (有 {", ".join(cams)}) —— 不做 ROI')
    else:
        log(f'警告: 找不到 {args.cameras} —— 不做 ROI')
    if cam is not None and os.path.isfile(args.car_model):
        car = CarModel.from_yaml(args.car_model)
    elif cam is not None:
        log(f'警告: 找不到車型 {args.car_model} —— 不做 ROI')

    det = None
    if not args.no_detect:
        model = args.model
        if not model and args.backend != 'blob':
            from car_loc_camera.detector import find_model
            model = find_model('')
        det = make_detector(model, imgsz=args.imgsz, conf=args.conf, class_id=args.class_id,
                            backend=args.backend, threads=args.threads, spin=args.spin)
        log(f'YOLO {type(det).__name__} {getattr(det, "path", model)} 暖機中 ...')
        import numpy as np
        t0 = time.perf_counter()
        det.detect(np.full((det.imgsz, det.imgsz, 3), 114, dtype=np.uint8))
        log(f'YOLO 暖機完成 ({time.perf_counter() - t0:.1f} s), 輸入 {det.imgsz}x{det.imgsz}')
    use_roi = not args.no_roi
    status = calib_status(args.cameras, args.name) if cam is not None else ''
    if use_roi and status.startswith('template'):
        # 外參是從 Isaac 抄來的: ROI 的視窗會開在錯的地方, ROI 裡找不到車時只剩每
        # --full-frame-period 秒一次的整張, 偵測頻率會掉到 ~1 Hz。校正好 (status 消失) 就自動開。
        log(f'警告: {args.name} 還沒校正 (calib.status = {status}) —— 不做 ROI, 每張都跑整張')
        use_roi = False
    roi = RoiDetector(cam, car, det, roi=use_roi, roi_scale=args.roi_scale,
                      roi_min=args.roi_min, roi_timeout=args.roi_timeout,
                      full_frame_period=args.full_frame_period, forward_deg=args.forward_deg,
                      log=log)

    # ---- 網路 ---------------------------------------------------------------------
    bridge = parse_hostport(args.bridge, DET_PORT)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(('0.0.0.0', args.odom_port))
    sock.setblocking(False)
    host = socket.gethostname()

    # ---- 相機 / 預覽 ----------------------------------------------------------------
    src = open_source(args.source, fps=args.fps, size=(args.width, args.height),
                      exposure_us=args.exposure_us, gain=args.gain,
                      exposure_frac=args.exposure_frac, name=args.name)
    preview = None
    if args.preview_port > 0:
        from .preview import Preview
        preview = Preview(args.name, port=args.preview_port, snap_dir=args.snap_dir)
        log(f'預覽網頁 http://{host}:{args.preview_port}/')
    if args.record:
        os.makedirs(args.record, exist_ok=True)

    stop = {'flag': False}

    def on_sig(*_):
        stop['flag'] = True
    signal.signal(signal.SIGTERM, on_sig)
    signal.signal(signal.SIGINT, on_sig)

    log(f'{args.name}: 來源 {args.source} {args.width}x{args.height} @ {args.fps:g} fps, '
        f'曝光 {"自動" if args.exposure_us <= 0 else f"{args.exposure_us:g} µs"} | '
        f'校正 {"有" if cam else "沒有"} | ROI {"開" if roi.roi else "關"} | '
        f'送到 {bridge or "(不送)"} | 錄影 {args.record or "關"}')

    seq = 0
    n_frames = 0
    n_rec = 0
    last_rec = 0.0
    last_status = time.monotonic()
    win_frames = 0
    odom_lag = []            # 影像時戳 - 收到的最新 odom 時戳 (s)
    last_meta = {}
    rec_paused = False
    try:
        while not stop['flag']:
            r = src.read()
            if r is None:
                break
            bgr, t_ns, meta = r
            if args.rotate == 180:
                bgr = cv2.flip(bgr, -1)          # 上下 + 左右 = 轉 180 度 (主電腦 0.09 ms/幀, Pi 沒量)
            last_meta = meta
            t = t_ns * 1e-9
            # 融合的位置 (非阻塞, 把排著的都讀掉, 留最新的)
            while True:
                rd, _, _ = select.select([sock], [], [], 0)
                if not rd:
                    break
                try:
                    data, _ = sock.recvfrom(4096)
                except BlockingIOError:
                    break
                m = decode(data)
                if m and m['type'] == 'odom':
                    roi.set_odom(m['t_ns'] * 1e-9, m['x'], m['y'], m['yaw'], m['v'], m['wz'])
            if roi.odom is not None:
                odom_lag.append(t - roi.odom[0])

            boxes, info = [], {}
            if det is not None:
                boxes, info = roi.process(bgr, t)
                if bridge:
                    try:
                        sock.sendto(encode_det(args.name, t_ns, boxes, seq, info['mode'],
                                               roi.infer_ms, meta.get('exp_us', 0.0), host),
                                    bridge)
                    except OSError as e:
                        if seq % 50 == 0:
                            log(f'送不出去 ({bridge}): {e}')
                seq += 1

            # 錄影
            if args.record and t - last_rec >= 1.0 / args.record_hz:
                want = args.record_when == 'all' or bool(boxes) or info.get('pred') is not None \
                    or random.random() < 0.05
                if want:
                    free = shutil.disk_usage(args.record).free / 1e9
                    if free < args.record_min_free_gb:
                        if not rec_paused:
                            log(f'磁碟只剩 {free:.1f} GB, 暫停錄影')
                        rec_paused = True
                    else:
                        import cv2
                        rec_paused = False
                        cv2.imwrite(os.path.join(args.record, frame_name(args.name, t_ns)), bgr,
                                    [cv2.IMWRITE_JPEG_QUALITY, 95])
                        n_rec += 1
                        last_rec = t

            n_frames += 1
            win_frames += 1
            now = time.monotonic()
            status = {'name': args.name, 'host': host, 't': t,
                      'fps': win_frames / max(now - last_status, 1e-3),
                      'exp_us': float(meta.get('exp_us') or 0.0),
                      'gain': float(meta.get('gain') or 0.0),
                      'mode': info.get('mode', ''), 'n_boxes': len(boxes),
                      'infer_ms': round(roi.infer_ms, 1), 'recorded': n_rec,
                      'odom': roi.odom is not None}
            if preview is not None:
                preview.update(bgr, info, t_ns, status)
            if now - last_status >= args.status_period:
                st = roi.stats_and_reset()
                lag = sorted(odom_lag)[len(odom_lag) // 2] if odom_lag else None
                msg = (f'{win_frames / (now - last_status):.1f} fps | 曝光 {status["exp_us"]:.0f} µs')
                if det is not None:
                    msg += (f' | 偵測率 {100.0 * st["det"] / max(st["img"], 1):.0f}% '
                            f'(roi {st["roi"]} / 整張 {st["full"]} / 略過 {st["skip"]}) '
                            f'| 推論 {st["infer_ms"]:.0f} ms')
                if det is not None:
                    msg += (' | 沒收到融合位置 (ROI 關, 全部跑整張)' if lag is None
                            else f' | 位置延遲 {lag * 1e3:.0f} ms')
                if det is not None and lag is not None and (lag < -0.05 or lag > 1.0):
                    msg += ' <- 不正常, 檢查對時 (PTP / chrony)'
                if args.record:
                    msg += f' | 已錄 {n_rec} 張'
                log(msg)
                last_status, win_frames, odom_lag = now, 0, []
            if args.max_frames and n_frames >= args.max_frames:
                break
    finally:
        src.close()
        if preview is not None:
            preview.close()
        sock.close()
        log(f'結束: 共 {n_frames} 幀, 送出 {seq} 則, 錄了 {n_rec} 張 (最後曝光 '
            f'{last_meta.get("exp_us", 0)} µs)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
