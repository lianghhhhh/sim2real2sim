#!/usr/bin/env python3
"""【主電腦】產生「8 台樹莓派一起看」的總覽網頁 (一個 HTML 檔, 用瀏覽器直接開)。

    src/env_cam/main_pc/setup/pis.sh view [scale [fps]]      # 平常用這個
    python3 pis_view.py --conf ../setup/pis.conf --out view.html --scale 0.25 --fps 2

每格 = 那台樹莓派預覽網頁的串流 `/stream.mjpg?scale=..&fps=..&focus=0` + 每 2 秒讀一次 `/status.json`。
影像不經過主電腦以外的地方, 也不經過車 (車在 Wi-Fi 上, 不要讓影像吃它的頻寬)。
樹莓派那邊每台只多一個觀看者: 縮小後壓 JPEG, 每秒 fps 次 (preview.py 同一種串流每幀只壓一次,
所以多開幾個分頁也不會加倍)。點畫面開那台的完整預覽網頁 (對焦、存校正照片用)。
只用標準函式庫。
"""
from __future__ import annotations

import argparse
import html
import os


def read_pis_conf(path):
    """pis.conf -> [(名字, IP)]。格式跟 pis.sh 一樣: `名字 IP [帳號]`, # 之後是備註, KEY=值 跳過。"""
    out = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if not line or '=' in line.split()[0]:
                continue
            parts = line.split()
            if len(parts) >= 2:
                out.append((parts[0], parts[1]))
    return out


PAGE_HEAD = """<!doctype html><html><head><meta charset="utf-8"><title>env_cam 總覽</title>
<style>body{background:#111;color:#ddd;font-family:sans-serif;margin:8px}
.g{display:grid;grid-template-columns:repeat(auto-fill,minmax(360px,1fr));gap:8px}
.t{background:#1b1b1b;border:1px solid #333;padding:4px}
.t img{width:100%;display:block;aspect-ratio:1456/1088;background:#000}
.n{font-weight:bold}.s{font-size:12px;color:#9c9;white-space:pre}.off{color:#c66}a{color:#8cf}</style>
</head><body>
<p>每格 = 那台樹莓派的預覽串流 (SCALE 倍, FPS fps, 不算對焦值)。點畫面開那台的完整預覽網頁 (對焦用)。
黃 = ROI, 藍 = 預測框, 綠 = YOLO。沒在跑的那台每 3 秒重試。</p>
<div class="g">
"""

TILE = """<div class="t"><span class="n">{name}</span> <small>{ip}</small>
<a href="{url}/" target="_blank"><img data-src="{url}/stream.mjpg?scale={scale}&amp;fps={fps}&amp;focus=0"></a>
<div class="s" data-st="{url}/status.json">…</div></div>
"""

PAGE_TAIL = """</div><script>
function load(img){img.src=img.dataset.src+'&t='+Date.now();}
document.querySelectorAll('img[data-src]').forEach(img=>{
  img.onerror=()=>setTimeout(()=>load(img),3000); load(img);});
setInterval(()=>document.querySelectorAll('[data-st]').forEach(async d=>{
  try{
    const s=await (await fetch(d.dataset.st,{cache:'no-store'})).json();
    d.className='s';
    d.textContent=`${(s.fps||0).toFixed(1)} fps  ${s.mode||'(只有預覽)'}  推論 ${s.infer_ms||0} ms  框 ${s.n_boxes||0}  `+
      `曝光 ${Math.round(s.exp_us||0)} µs  增益 ${(s.gain||0).toFixed(1)}  ${s.odom?'有融合位置':'沒收到融合位置'}`;
  }catch(e){d.className='s off';d.textContent='連不到 (沒在跑? pis.sh status)';}
}),2000);
</script></body></html>
"""


def build_page(pis, scale, fps, port=8080):
    tiles = ''.join(TILE.format(name=html.escape(n), ip=html.escape(ip),
                                url=f'http://{html.escape(ip)}:{port}', scale=scale, fps=fps)
                    for n, ip in pis)
    return PAGE_HEAD.replace('SCALE', str(scale)).replace('FPS', str(fps)) + tiles + PAGE_TAIL


def main(argv=None):
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--conf', default=os.path.join(here, '..', 'setup', 'pis.conf'))
    ap.add_argument('--out', default='pis_view.html')
    ap.add_argument('--scale', type=float, default=0.25, help='串流縮放 (0.1–1); 0.25 = 364x272')
    ap.add_argument('--fps', type=float, default=2.0, help='每台每秒幾張 (0.2–10)')
    ap.add_argument('--port', type=int, default=8080)
    a = ap.parse_args(argv)
    pis = read_pis_conf(a.conf)
    if not pis:
        raise SystemExit(f'{a.conf} 裡沒有樹莓派')
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, 'w', encoding='utf-8') as f:
        f.write(build_page(pis, a.scale, a.fps, a.port))
    print(f'總覽網頁 ({len(pis)} 台): {os.path.abspath(a.out)}')
    print(f"用瀏覽器開: xdg-open '{os.path.abspath(a.out)}'  (主電腦要在樹莓派的網段上, 樹莓派要先 start)")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
