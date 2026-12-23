#!/usr/bin/env python3
"""樹莓派上的預覽網頁 (只用標準函式庫 + OpenCV)。

    http://<樹莓派 IP>:8080/            即時畫面 + 狀態 (對焦、對準、看 ROI 與偵測框)
    http://<樹莓派 IP>:8080/snap.png    存一張**全解析度、沒有疊圖**的 PNG 並下載 (校正用)
    http://<樹莓派 IP>:8080/status.json
    http://<樹莓派 IP>:8080/stream.mjpg?scale=0.25&fps=2&focus=0
                                        只要影像串流; 主電腦的 8 格總覽 (pis.sh view) 用這個
                                        scale 縮放 (0.1–1, 預設 0.5), fps (0.2–10, 預設 4), focus=0 不算對焦值

疊圖: 黃 = ROI 視窗, 藍 = 預測框 (車型投影), 綠 = YOLO 的框。
左上角的 focus 是畫面中央的 Laplacian 變異數 —— 轉對焦環時讓它最大。
沒有人開網頁時不壓 JPEG, 不吃 CPU; 很多人看同一種串流時每幀只壓一次 (共用)。
"""
from __future__ import annotations

import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>{name}</title>
<style>body{{background:#111;color:#ddd;font-family:sans-serif;margin:12px}}
img{{max-width:100%;border:1px solid #444}} a{{color:#8cf}} pre{{font-size:13px}}</style></head>
<body><h3>{name}</h3>
<p><a href="/snap.png" download>存一張全解析度 PNG (校正用)</a> ·
<a href="/status.json">status.json</a></p>
<img src="/stream.mjpg"><pre id="s"></pre>
<script>setInterval(async()=>{{try{{const r=await fetch('/status.json');
document.getElementById('s').textContent=JSON.stringify(await r.json(),null,1)}}catch(e){{}}}},1000)</script>
</body></html>"""


def focus_measure(bgr) -> float:
    import cv2
    h, w = bgr.shape[:2]
    c = bgr[h // 4:3 * h // 4, w // 4:3 * w // 4]
    g = cv2.cvtColor(c, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


def draw_overlay(bgr, info, scale=0.5, text=''):
    import cv2
    import numpy as np
    img = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    info = info or {}
    roi = info.get('roi')
    if roi is not None:
        x0, y0, s = [int(v * scale) for v in roi]
        cv2.rectangle(img, (x0, y0), (x0 + s, y0 + s), (0, 255, 255), 2)
    pred = info.get('pred')
    if pred is not None:
        p = (np.asarray(pred) * scale).astype(int)
        cv2.rectangle(img, (p[0], p[1]), (p[2], p[3]), (255, 0, 0), 2)
    for b in info.get('img_boxes') or []:
        x1, y1, x2, y2, c = [float(v) for v in b[:5]]
        cv2.rectangle(img, (int(x1 * scale), int(y1 * scale)),
                      (int(x2 * scale), int(y2 * scale)), (0, 255, 0), 2)
        cv2.putText(img, f'{c:.2f}', (int(x1 * scale), int(y1 * scale) - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    if text:
        cv2.putText(img, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(img, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    return img


class Preview:
    def __init__(self, name, port=8080, snap_dir='snaps', fps=4.0, scale=0.5):
        self.name = name
        self.snap_dir = snap_dir
        self.period = 1.0 / fps
        self.scale = scale
        self.lock = threading.Lock()
        self.frame = None        # (bgr, info, t_ns)
        self.status = {}
        self.clients = 0
        self.seq = 0
        self.enc_lock = threading.Lock()
        self.enc_cache = {}      # (scale, focus) -> (seq, jpeg bytes): 同一幀、同一種串流只壓一次
        outer = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):  # 不要每個 request 印一行
                pass

            def do_GET(self):
                try:
                    if self.path in ('/', '/index.html'):
                        self._send(200, 'text/html; charset=utf-8',
                                   PAGE.format(name=outer.name).encode())
                    elif self.path.startswith('/status.json'):
                        with outer.lock:
                            s = dict(outer.status)
                        # 主電腦的總覽頁 (file://) 要讀得到
                        self._send(200, 'application/json', json.dumps(s).encode(),
                                   {'Access-Control-Allow-Origin': '*'})
                    elif self.path.startswith('/snap'):
                        self._snap()
                    elif self.path.startswith('/stream.mjpg'):
                        self._stream()
                    else:
                        self._send(404, 'text/plain', b'not found')
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def _send(self, code, ctype, body, extra=None):
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                for k, v in (extra or {}).items():
                    self.send_header(k, v)
                self.end_headers()
                self.wfile.write(body)

            def _snap(self):
                import cv2
                with outer.lock:
                    fr = outer.frame
                if fr is None:
                    return self._send(503, 'text/plain', b'no frame yet')
                bgr, _, t_ns = fr
                ok, buf = cv2.imencode('.png', bgr)
                fn = f'{outer.name}_{t_ns // 1_000_000_000}_{t_ns % 1_000_000_000:09d}.png'
                try:
                    os.makedirs(outer.snap_dir, exist_ok=True)
                    with open(os.path.join(outer.snap_dir, fn), 'wb') as f:
                        f.write(buf.tobytes())
                except OSError:
                    pass
                self.send_response(200)
                self.send_header('Content-Type', 'image/png')
                self.send_header('Content-Disposition', f'attachment; filename="{fn}"')
                self.send_header('Content-Length', str(len(buf)))
                self.end_headers()
                self.wfile.write(buf.tobytes())

            def _stream(self):
                q = parse_qs(urlsplit(self.path).query)

                def arg(k, default, lo, hi):
                    try:
                        return min(max(float(q[k][0]), lo), hi)
                    except (KeyError, ValueError, IndexError):
                        return default
                scale = round(arg('scale', outer.scale, 0.1, 1.0), 3)
                period = 1.0 / arg('fps', 1.0 / outer.period, 0.2, 10.0)
                focus = q.get('focus', ['1'])[0] != '0'
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                with outer.lock:
                    outer.clients += 1
                last = -1
                try:
                    while True:
                        time.sleep(period)
                        r = outer.jpeg(scale, focus, last)
                        if r is None:
                            continue
                        last, buf = r
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(buf)).encode() + b'\r\n\r\n'
                                         + buf + b'\r\n')
                finally:
                    with outer.lock:
                        outer.clients -= 1

        self.httpd = ThreadingHTTPServer(('0.0.0.0', int(port)), H)
        self.httpd.daemon_threads = True
        self.th = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.th.start()

    def jpeg(self, scale, focus, last_seq):
        """最新一幀的疊圖 JPEG -> (seq, bytes); 跟 last_seq 同一幀 (或還沒有影像) 回 None。
        同一個 (scale, focus) 每幀只壓一次, 幾個人一起看也一樣。"""
        import cv2
        with self.lock:
            fr, seq, st = self.frame, self.seq, dict(self.status)
        if fr is None or seq == last_seq:
            return None
        key = (scale, focus)
        with self.enc_lock:
            hit = self.enc_cache.get(key)
            if hit is not None and hit[0] == seq:
                return hit
            bgr, info, _ = fr
            txt = (f"exp {st.get('exp_us', 0):.0f}us  fps {st.get('fps', 0):.1f}  "
                   f"{info.get('mode', '') if info else ''}")
            if focus:
                txt = f'focus {focus_measure(bgr):.0f}  ' + txt
            img = draw_overlay(bgr, info, scale, txt)
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if not ok:
                return None
            self.enc_cache = {k: v for k, v in self.enc_cache.items() if v[0] == seq}
            self.enc_cache[key] = (seq, buf.tobytes())
            return self.enc_cache[key]

    def update(self, bgr, info, t_ns, status):
        """主迴圈每一幀呼叫: 只存參考, 不複製、不壓縮 (那是網頁那條 thread 的事)。"""
        with self.lock:
            self.frame = (bgr, info, t_ns)
            self.seq += 1
            self.status = status

    def close(self):
        self.httpd.shutdown()
