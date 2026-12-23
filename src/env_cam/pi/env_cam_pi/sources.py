#!/usr/bin/env python3
"""影像來源。每個來源的 read() 回 (bgr, t_ns, meta) 或 None (結束)。

    picamera2            樹莓派 + Global Shutter Camera (實際要用的)
    opencv:0             USB webcam / 筆電鏡頭 (設備到之前測整條流程用; 時戳 = 收到的時刻)
    video:/path/x.mp4    影片檔
    dir:/path/frames     一個資料夾的影像 (檔名有時戳就用它, 見 frame_name)
    ros:/env_cam_0/rgb   訂閱 ROS 影像 (在 Isaac 上演練: 時戳 = 影像的 header.stamp)

t_ns 一律是「曝光時刻」, 跟融合節點用同一個時鐘 —— 實體系統是對到主電腦 (chrony / PTP) 的系統時鐘,
Isaac 演練時是模擬時間。
"""
from __future__ import annotations

import os
import re
import threading
import time

FRAME_RE = re.compile(r'(?P<cam>.+)_(?P<sec>\d+)_(?P<nsec>\d{9})\.(?:jpg|png)$')


def frame_name(cam: str, t_ns: int, ext: str = 'jpg') -> str:
    """錄影的檔名: cam0_1764650000_123456789.jpg (秒_奈秒, 曝光時刻)"""
    return f'{cam}_{t_ns // 1_000_000_000}_{t_ns % 1_000_000_000:09d}.{ext}'


def parse_frame_name(path: str):
    m = FRAME_RE.match(os.path.basename(path))
    if not m:
        return None, None
    return m.group('cam'), int(m.group('sec')) * 1_000_000_000 + int(m.group('nsec'))


# --------------------------------------------------------------------------- picamera2
class Picamera2Source:
    """size: 解析度 (IMX296 全畫面 1456x1088); fps: 相機的幀率 (= 處理頻率, 不要排隊);
    exposure_us: 0 = 自動曝光; gain: 0 = 自動。"""

    def __init__(self, size=(1456, 1088), fps=10.0, exposure_us=3000, gain=0.0,
                 exposure_frac=-0.5, camera_index=0):
        from picamera2 import Picamera2
        from .common import sensor_to_realtime_ns
        self._to_rt = sensor_to_realtime_ns
        self.exposure_frac = float(exposure_frac)
        self.cam = Picamera2(camera_index)
        period = int(round(1e6 / float(fps)))
        controls = {'FrameDurationLimits': (period, period)}
        # 只固定曝光時間、不關 AE: 樹莓派的 AGC 在曝光時間被固定時會改用增益補亮度
        # (= 「固定快門、自動增益」)。gain > 0 才連增益一起固定。
        if exposure_us and exposure_us > 0:
            controls['ExposureTime'] = int(exposure_us)
        if gain and gain > 0:
            controls['AnalogueGain'] = float(gain)
        # RGB888 在記憶體裡的順序是 B, G, R —— 直接就是 OpenCV 的 BGR
        kw = dict(main={'size': tuple(size), 'format': 'RGB888'}, controls=controls,
                  buffer_count=4)
        try:
            cfg = self.cam.create_video_configuration(queue=False, **kw)
        except TypeError:                     # 舊版 picamera2 沒有 queue 參數
            cfg = self.cam.create_video_configuration(**kw)
        self.cam.configure(cfg)
        self.cam.start()
        self.size = tuple(size)

    def read(self):
        req = self.cam.capture_request()
        try:
            bgr = req.make_array('main').copy()
            md = req.get_metadata()
        finally:
            req.release()
        exp = float(md.get('ExposureTime', 0.0))
        ts = md.get('SensorTimestamp')
        if ts is None:
            t_ns = time.time_ns()
        else:
            t_ns = self._to_rt(int(ts), exp, self.exposure_frac)
        return bgr, t_ns, {'exp_us': exp, 'gain': md.get('AnalogueGain', 0.0),
                           'lux': md.get('Lux'), 'sensor_ts': ts}

    def close(self):
        try:
            self.cam.stop()
            self.cam.close()
        except Exception:  # noqa: BLE001
            pass


# --------------------------------------------------------------------------- OpenCV
class OpenCVSource:
    """webcam / 影片。時戳 = 讀到的時刻 (webcam 的延遲沒扣, 只適合測流程, 不適合量精度)。"""

    def __init__(self, spec, fps=10.0, size=None):
        import cv2
        self.cv2 = cv2
        self.cap = cv2.VideoCapture(spec)
        if not self.cap.isOpened():
            raise RuntimeError(f'打不開 {spec}')
        if size:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        self.is_file = isinstance(spec, str)
        self.period = 1.0 / float(fps) if fps > 0 else 0.0
        self.last = 0.0

    def read(self):
        if self.is_file and self.period:
            dt = self.last + self.period - time.monotonic()
            if dt > 0:
                time.sleep(dt)
            self.last = time.monotonic()
        ok, bgr = self.cap.read()
        if not ok:
            return None
        return bgr, time.time_ns(), {}

    def close(self):
        self.cap.release()


class DirSource:
    """一個資料夾的影像, 依檔名排序。檔名是 frame_name() 的格式就用裡面的時戳。"""

    def __init__(self, path, fps=10.0, loop=False):
        import cv2
        self.cv2 = cv2
        exts = ('.jpg', '.jpeg', '.png', '.bmp')
        self.files = sorted(os.path.join(path, f) for f in os.listdir(path)
                            if f.lower().endswith(exts))
        if not self.files:
            raise RuntimeError(f'{path} 裡沒有影像')
        self.i = 0
        self.loop = loop
        self.period = 1.0 / float(fps) if fps > 0 else 0.0
        self.last = 0.0

    def read(self):
        if self.i >= len(self.files):
            if not self.loop:
                return None
            self.i = 0
        if self.period:
            dt = self.last + self.period - time.monotonic()
            if dt > 0:
                time.sleep(dt)
            self.last = time.monotonic()
        f = self.files[self.i]
        self.i += 1
        _, t = parse_frame_name(f)
        return self.cv2.imread(f), (t if t is not None else time.time_ns()), {'file': f}

    def close(self):
        pass


# --------------------------------------------------------------------------- ROS
class RosImageSource:
    """訂閱 sensor_msgs/Image (Isaac 的 /env_cam_i/rgb)。只在有 ROS 的地方用得到。

    QoS 用 RELIABLE + depth 1, 理由見 car_loc_multicam/detector_node.py 的 image_qos。
    """

    def __init__(self, topic, node_name='env_cam_pi_ros_source'):
        import rclpy
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Image
        from cv_bridge import CvBridge
        if not rclpy.ok():
            rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node(node_name.replace('/', '_'))
        self.bridge = CvBridge()
        self.cond = threading.Condition()
        self.msg = None
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.node.create_subscription(Image, topic, self._cb, qos)
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()

    def _spin(self):
        try:
            self.rclpy.spin(self.node)
        except Exception:  # noqa: BLE001  (shutdown 時)
            pass

    def _cb(self, m):
        with self.cond:
            self.msg = m
            self.cond.notify()

    def read(self):
        with self.cond:
            while self.msg is None:
                if not self.cond.wait(timeout=5.0):
                    print('[ros source] 5 s 沒有影像 ...', flush=True)
            m, self.msg = self.msg, None
        bgr = self.bridge.imgmsg_to_cv2(m, desired_encoding='bgr8')
        t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        return bgr, t, {}

    def close(self):
        try:
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


def open_source(spec: str, *, fps=10.0, size=(1456, 1088), exposure_us=3000, gain=0.0,
                exposure_frac=-0.5, name='env_cam'):
    if spec in ('picamera2', 'pi', ''):
        return Picamera2Source(size=size, fps=fps, exposure_us=exposure_us, gain=gain,
                               exposure_frac=exposure_frac)
    kind, _, arg = spec.partition(':')
    if kind == 'opencv':
        return OpenCVSource(int(arg) if arg.isdigit() else arg, fps=fps, size=size)
    if kind == 'video':
        return OpenCVSource(arg, fps=fps)
    if kind == 'dir':
        return DirSource(arg, fps=fps)
    if kind == 'ros':
        return RosImageSource(arg, node_name=f'{name}_ros_source')
    raise ValueError(f'不認得的影像來源 {spec!r} (picamera2 | opencv:0 | video:檔案 | dir:資料夾 | ros:topic)')
