#!/usr/bin/env python3
"""在瀏覽器裡點出每張照片上「地上標記點」的像素位置 -> clicks/<相機>.json (給 calib_extrinsics.py)。

    python3 tools/click_markers.py car_run_data/env_cam/extrinsics/*.png --out car_run_data/env_cam/clicks \\
        --markers car_run_data/env_cam/markers_map.csv          # 給了就把「目前的外參預測它在哪」畫成灰點, 方便認編號
    然後瀏覽器開 http://localhost:8765/

操作: 左鍵點標記點中心 -> 輸入編號。點在已經標過的點上 -> 改編號 (清空 = 刪掉)。
滾輪 / 按鈕縮放 (放大到 3x 再點比較準)。每點一下就自動存檔。
只需要 Python 標準函式庫 (要畫預測點才需要 numpy + PyYAML)。

照片檔名是預覽網頁存的 `env_cam_0_<秒>_<奈秒>.png` 時, 相機名字從檔名來; 不是的話用 --cam 指定
(只能一張)。像素用「像素左緣 = 整數」的連續座標 (跟 YOLO / camera_model.py 一樣)。
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

NAME_RE = re.compile(r'(?P<cam>.+?)_\d+_\d{9}\.(png|jpg)$')

PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>標記點</title>
<style>body{background:#111;color:#ddd;font-family:sans-serif;margin:8px}
#wrap{overflow:auto;max-height:86vh;border:1px solid #444} button,select{font-size:15px}
.hint{color:#999;font-size:13px}</style></head><body>
<select id="sel"></select>
<button onclick="zoom(0.5)">0.5x</button><button onclick="zoom(1)">1x</button>
<button onclick="zoom(2)">2x</button><button onclick="zoom(3)">3x</button>
<span id="info"></span>
<div class="hint">左鍵點標記點中心 → 輸入編號; 點已標的點可改編號 (清空 = 刪)。灰色 = 目前外參預測的位置 (只是提示)。</div>
<div id="wrap"><canvas id="c"></canvas></div>
<script>
let imgs=[], cur=0, Z=1, img=new Image(), pts={}, pred={};
const c=document.getElementById('c'), g=c.getContext('2d');
async function load(){ imgs=await (await fetch('/list')).json();
  const s=document.getElementById('sel'); s.innerHTML='';
  imgs.forEach((m,i)=>{const o=document.createElement('option');o.value=i;o.text=m.cam+'  ('+m.file+')';s.add(o)});
  s.onchange=()=>open(+s.value); open(0);}
async function open(i){cur=i; const m=imgs[i];
  const d=await (await fetch('/clicks?i='+i)).json(); pts=d.points||{}; pred=d.pred||{};
  img=new Image(); img.onload=()=>{zoom(Z)}; img.src='/img?i='+i;}
function zoom(z){Z=z; c.width=img.width*Z; c.height=img.height*Z; draw();}
function draw(){g.drawImage(img,0,0,c.width,c.height); g.font='bold 14px sans-serif';
  for(const [k,p] of Object.entries(pred)){dot(p,'#aaa',k,4)}
  for(const [k,p] of Object.entries(pts)){dot(p,'#f33',k,6)}
  document.getElementById('info').textContent=' '+imgs[cur].cam+': '+Object.keys(pts).length+' 點';}
function dot(p,col,k,r){const x=p[0]*Z,y=p[1]*Z; g.strokeStyle=col; g.lineWidth=2;
  g.beginPath();g.arc(x,y,r,0,7);g.stroke(); g.beginPath();g.moveTo(x-r-4,y);g.lineTo(x+r+4,y);
  g.moveTo(x,y-r-4);g.lineTo(x,y+r+4);g.stroke(); g.fillStyle=col; g.fillText(k,x+8,y-8);}
c.onclick=async(e)=>{const u=e.offsetX/Z, v=e.offsetY/Z; let hit=null;
  for(const [k,p] of Object.entries(pts)){ if(Math.hypot(p[0]-u,p[1]-v)*Z<10) hit=k; }
  if(hit!==null){ const n=prompt('標記點 '+hit+' 改成 (清空 = 刪掉)',hit); if(n===null) return;
    const p=pts[hit]; delete pts[hit]; if(n.trim()) pts[n.trim()]=p; }
  else { const n=prompt('這個標記點的編號'); if(!n||!n.trim()) return; pts[n.trim()]=[+u.toFixed(2),+v.toFixed(2)]; }
  draw(); await fetch('/save?i='+cur,{method:'POST',body:JSON.stringify(pts)}); };
c.onwheel=(e)=>{ if(!e.ctrlKey) return; e.preventDefault(); zoom(Math.max(0.25,Math.min(4,Z*(e.deltaY<0?1.25:0.8)))); };
load();
</script></body></html>"""


def predicted_points(cam_name, cameras, markers):
    """目前 yaml 的外參 (就算只是 Isaac 抄來的) 預測每個標記點在畫面哪裡。失敗就回 {}。"""
    if not (cameras and markers and os.path.isfile(cameras) and os.path.isfile(markers)):
        return {}
    try:
        import envcam_yaml
        envcam_yaml.ensure_import_path()
        import numpy as np
        from car_loc_multicam.camera_model import Z_MIN, load_cameras
        from markers_io import read_markers
        cams = {c.name: c for c in load_cameras(cameras)}
        cam = cams.get(cam_name)
        if cam is None:
            return {}
        out = {}
        for mid, p in read_markers(markers).items():
            Pc = cam.to_cam(np.array([p]))
            if Pc[0, 2] < Z_MIN:
                continue
            u, v = cam.project(Pc)[0]
            if -50 <= u <= cam.width + 50 and -50 <= v <= cam.height + 50:
                out[mid] = [round(float(u), 1), round(float(v), 1)]
        return out
    except Exception as e:  # noqa: BLE001
        print(f'(畫不出預測點: {e})')
        return {}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('images', nargs='+')
    ap.add_argument('--out', default='car_run_data/env_cam/clicks', help='存 <相機>.json 的資料夾')
    ap.add_argument('--cam', default='', help='只有一張、檔名不是 env_cam_N_... 時用')
    ap.add_argument('--markers', default='', help='標記點座標 CSV (畫預測點用, 可省略)')
    ap.add_argument('--cameras', default='', help='env_cameras_real.yaml (畫預測點用)')
    ap.add_argument('--port', type=int, default=8765)
    a = ap.parse_args(argv)
    if a.markers and not a.cameras:
        import envcam_yaml
        a.cameras = envcam_yaml.default_cameras_path()

    items = []
    for f in a.images:
        m = NAME_RE.match(os.path.basename(f))
        cam = a.cam or (m.group('cam') if m else os.path.splitext(os.path.basename(f))[0])
        items.append({'cam': cam, 'file': os.path.abspath(f)})
    os.makedirs(a.out, exist_ok=True)

    def clicks_path(i):
        return os.path.join(a.out, f"{items[i]['cam']}.json")

    class H(BaseHTTPRequestHandler):
        def log_message(self, *x):
            pass

        def _send(self, body, ctype='application/json'):
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _i(self):
            return int(parse_qs(urlparse(self.path).query).get('i', ['0'])[0])

        def do_GET(self):
            u = urlparse(self.path).path
            if u == '/':
                return self._send(PAGE.encode(), 'text/html; charset=utf-8')
            if u == '/list':
                return self._send(json.dumps([{'cam': it['cam'], 'file': os.path.basename(it['file'])}
                                              for it in items]).encode())
            if u == '/img':
                it = items[self._i()]
                with open(it['file'], 'rb') as f:
                    data = f.read()
                return self._send(data, 'image/png' if it['file'].endswith('.png') else 'image/jpeg')
            if u == '/clicks':
                i = self._i()
                d = {}
                if os.path.exists(clicks_path(i)):
                    with open(clicks_path(i), encoding='utf-8') as f:
                        d = json.load(f)
                d['pred'] = predicted_points(items[i]['cam'], a.cameras, a.markers)
                return self._send(json.dumps(d).encode())
            self.send_error(404)

        def do_POST(self):
            i = self._i()
            n = int(self.headers.get('Content-Length', '0'))
            pts = json.loads(self.rfile.read(n).decode('utf-8'))
            with open(clicks_path(i), 'w', encoding='utf-8') as f:
                json.dump({'cam': items[i]['cam'], 'image': items[i]['file'], 'points': pts}, f,
                          indent=1, ensure_ascii=False)
            self._send(b'{"ok":true}')

    srv = ThreadingHTTPServer(('0.0.0.0', a.port), H)
    print(f'{len(items)} 張照片。瀏覽器開 http://localhost:{a.port}/  (Ctrl-C 結束; 點完會自動存在 {a.out}/)')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
