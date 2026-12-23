#!/usr/bin/env python3
"""實體車的車型: kros_car.usd 的外形 + 實體車的手臂姿勢 + 斜靠的筆電 -> config/car_model_real.yaml

**只讀 USD, 不改它**, 也不用開 Isaac。跟 car_loc_multicam/scripts/export_from_usd.py 一樣取
visual 幾何的凸包, 差在兩件 USD 裡跟實體車不一樣的東西:

* 手臂: USD 的關節在 Play 之後被驅動到 arm_1 60 / arm_2 180 度 (往前伸到 x=+0.367 m)。
  實體車手臂收在車頭、夾爪朝上偏後 —— 這裡直接把兩個關節轉到 --arm1 / --arm2 (度, 跟 Isaac
  的 drive target 同一套角度; 60 / 180 會得到跟 Play 之後一樣的外形, 已驗證)。
* 筆電: USD 的 /kros_car/laptop 是一塊**平放**的方塊 (不在 visuals 底下, export_from_usd.py
  也不會算到)。實體車的筆電是斜靠在塔上的 —— 用 --laptop 給「後下緣」的位置和傾角。
  YOLO 的框包含它, 而它是車上最高、最後面的東西, 漏掉的話框的上緣差 10~25 px。

需要 pxr。主電腦本身和 run.sh 的 image 都沒有, 用一個 venv:

    python3 -m venv /tmp/usdenv && /tmp/usdenv/bin/pip install usd-core numpy
    /tmp/usdenv/bin/python src/env_cam/main_pc/tools/car_model_real.py            # 先看範圍
    /tmp/usdenv/bin/python src/env_cam/main_pc/tools/car_model_real.py --write    # 寫進 car_model_real.yaml

寫完用 fit_car_model.py 對錄到的框檢查 (見 README), 再 pis.sh deploy + car-sync。
"""
import argparse
import datetime
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'car_loc_multicam', 'scripts'))
try:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
except ImportError:
    sys.exit('需要 pxr: python3 -m venv /tmp/usdenv && /tmp/usdenv/bin/pip install usd-core numpy, '
             '再用 /tmp/usdenv/bin/python 跑這支')
from export_from_usd import _gprim_points, support_points, write_hull  # noqa: E402

AXES = {'X': (1, 0, 0), 'Y': (0, 1, 0), 'Z': (0, 0, 1)}


def load(usd, car):
    """每個連桿的世界矩陣 (列向量在左), 每個連桿的 visual 點 (世界), 所有關節。"""
    st = Usd.Stage.Open(usd)
    T = Usd.TimeCode.Default()
    links, pts = {}, {}
    for c in st.GetPrimAtPath(car).GetChildren():
        if c.HasAPI(UsdPhysics.RigidBodyAPI):
            links[c.GetName()] = np.array(UsdGeom.Xformable(c).ComputeLocalToWorldTransform(T))
    for p in Usd.PrimRange(st.GetPrimAtPath(car), Usd.TraverseInstanceProxies()):
        path = p.GetPath().pathString
        if not p.IsA(UsdGeom.Gprim) or '/visuals' not in path:
            continue
        if UsdGeom.Imageable(p).ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        V = _gprim_points(p)
        if V is None or not len(V):
            continue
        M = np.array(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(T))
        pts.setdefault(path, (path.split('/')[2], []))[1].append((np.c_[V, np.ones(len(V))] @ M)[:, :3])
    pts = {k: (ln, np.vstack(v)) for k, (ln, v) in pts.items()}
    joints = {}
    for p in st.GetPrimAtPath(car + '/joints').GetChildren():
        j = UsdPhysics.Joint(p)
        b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
        if b0 and b1:
            joints[p.GetName()] = dict(
                b0=b0[0].name, b1=b1[0].name, lp0=np.array(j.GetLocalPos0Attr().Get()),
                lr0=j.GetLocalRot0Attr().Get(),
                axis=UsdPhysics.RevoluteJoint(p).GetAxisAttr().Get() if p.IsA(UsdPhysics.RevoluteJoint) else None)
    lap = st.GetPrimAtPath(car + '/laptop')
    lap_size = None
    if lap:
        m = np.array(UsdGeom.Xformable(lap).ComputeLocalToWorldTransform(T))
        s = UsdGeom.Cube(lap).GetSizeAttr().Get() or 2.0
        lap_size = np.linalg.norm(m[:3, :3], axis=1) * s          # 長 (x), 寬 (y), 厚 (z)
    base = np.array(UsdGeom.Xformable(st.GetPrimAtPath(car + '/base_link')).ComputeLocalToWorldTransform(T))
    return links, pts, joints, lap_size, base


def _children(joints, root):
    ch = {}
    for j in joints.values():
        ch.setdefault(j['b0'], []).append(j['b1'])
    out, todo = set(), [root]
    while todo:
        n = todo.pop()
        if n not in out:
            out.add(n)
            todo += ch.get(n, [])
    return out


def _rot(axis, ang):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def set_joint(links, pts, joints, name, deg):
    """關節從 USD 的編輯姿勢 (角度 0) 轉 deg 度: 子樹的連桿與點一起轉 (就地修改)。"""
    j = joints[name]
    M = links[j['b0']]
    pos = j['lp0'] @ M[:3, :3] + M[3, :3]
    axis = np.array(AXES[j['axis']]) @ np.array(Gf.Matrix4d().SetRotate(j['lr0']))[:3, :3] @ M[:3, :3]
    R = _rot(axis, math.radians(deg))
    sub = _children(joints, j['b1'])
    for k, (ln, P) in pts.items():
        if ln in sub:
            pts[k] = (ln, (P - pos) @ R.T + pos)
    for ln in sub:
        L = links[ln]
        L[:3, :3] = L[:3, :3] @ R.T
        L[3, :3] = (L[3, :3] - pos) @ R.T + pos


def laptop_corners(x_rear, z_rear, pitch_deg, size):
    """斜靠的筆電: 後下緣在 (x_rear, z_rear) (base_link, m), 往車頭方向抬高 pitch 度。"""
    L, W, H = size
    c, s = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    u, n, o = np.array([c, 0, s]), np.array([-s, 0, c]), np.array([x_rear, 0.0, z_rear])
    return np.array([o + a * L * u + b * H * n + [0, y, 0]
                     for a in (0, 1) for b in (0, 1) for y in (-W / 2, W / 2)])


HEADER = """# ============================================================================================
# 實體車的車型 (給樹莓派的 ROI 與融合的視線量測用)。**別手改**, 用這支重新產生:
#   src/env_cam/main_pc/tools/car_model_real.py {args}
# 來源 {usd} (只讀) 的 visual 幾何, 加上兩件 USD 跟實體車不一樣的東西:
#   * 手臂收在車頭、夾爪朝上偏後: arm_1 {arm1:g} / arm_2 {arm2:g} 度 (USD Play 之後是 60 / 180, 往前伸)
#   * 筆電斜靠在塔上: 後下緣 x {lx:+.3f} z {lz:+.3f} m, 傾角 {lp:g} 度, 尺寸 {ls} m (USD 裡是平放的)
#     筆電上前緣因此在 x {tx:+.3f} z {tz:+.3f} m
# 實體車 YOLO 的框包住整台車 (夾爪、手臂、LiDAR、筆電都算), 所以不排除任何零件{excl}。
# 手臂姿勢 / 筆電擺法改了就要重跑, 不然框的上緣會差 10~25 px、定位偏幾公分。
# 2026-12-23 的預設值: 筆電後下緣是捲尺量的 (後輪中心後 7 cm、離地 15 cm -> x -0.214, z +0.108);
#   手臂姿勢 (照片目測) 和筆電傾角 (沒量, 25~28 度一樣好) 是對 static_02 的框挑的, 再用 static_01 驗證
#   (fit_car_model.py, 後半段反推位置 vs LiDAR, 不加 edge_bias):
#                       static_02 (挑參數用)        static_01 (驗證)
#     舊 (Isaac 車型)   每邊 9.3 px, RMS 5.74 cm    每邊 9.3 px, RMS 7.55 cm
#     這個              每邊 4.7 px, RMS 3.45 cm    每邊 6.1 px, RMS 4.7 cm
# ============================================================================================
"""


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--usd', default=os.path.join(REPO, 'kros_car.usd'))
    ap.add_argument('--car', default='/kros_car')
    ap.add_argument('--arm1', type=float, default=90.0, help='arm_1_joint 角度 (度)')
    ap.add_argument('--arm2', type=float, default=0.0, help='arm_2_joint 角度 (度)')
    ap.add_argument('--laptop', default='-0.2136,0.1084,26',
                    help='筆電後下緣 x,z (base_link, m; base_link 離地 0.042) 與傾角 (度); none = 不加')
    ap.add_argument('--laptop-size', default='',
                    help='長,寬,厚 (m); 空 = 用 USD /kros_car/laptop 的 (0.24,0.34,0.035)')
    ap.add_argument('--exclude', default='', help='逗號分隔; prim 路徑含其中任一字串的零件不算')
    ap.add_argument('--out', default=os.path.join(REPO, 'src', 'env_cam', 'config', 'car_model_real.yaml'))
    ap.add_argument('--write', action='store_true', help='寫檔 (沒給只印範圍)')
    a = ap.parse_args(argv)

    links, pts, joints, lap_size, base = load(a.usd, a.car)
    set_joint(links, pts, joints, 'arm_1_joint', a.arm1)
    set_joint(links, pts, joints, 'arm_2_joint', a.arm2)
    ex = [e.strip() for e in a.exclude.split(',') if e.strip()]
    P = [P for k, (ln, P) in pts.items() if not any(e in k for e in ex)]
    inv = np.linalg.inv(base)
    P = (np.c_[np.vstack(P), np.ones(sum(len(p) for p in P))] @ inv)[:, :3]
    lap = None
    if a.laptop.lower() != 'none':
        size = ([float(v) for v in a.laptop_size.split(',')] if a.laptop_size else
                (lap_size if lap_size is not None else [0.24, 0.34, 0.035]))
        lx, lz, lp = (float(v) for v in a.laptop.split(','))
        lap = laptop_corners(lx, lz, lp, size)
        P = np.vstack([P, lap])
    H = support_points(P)
    lo, hi = P.min(axis=0), P.max(axis=0)
    print(f'手臂 arm_1 {a.arm1:g} / arm_2 {a.arm2:g} 度; 外形 x {lo[0]:+.3f}~{hi[0]:+.3f}, '
          f'y {lo[1]:+.3f}~{hi[1]:+.3f}, z {lo[2]:+.3f}~{hi[2]:+.3f} m; 凸包 {len(H)} 點')
    if lap is not None:
        top = lap[np.argmax(lap[:, 2])]
        print(f'筆電 {np.round(size, 3).tolist()} m, 後下緣 ({lx:+.3f}, {lz:+.3f}), 上前緣 ({top[0]:+.3f}, {top[2]:+.3f})'
              f' -> 離地 {top[2] - lo[2]:.3f} m')
    if not a.write:
        print('(沒給 --write, 沒寫檔)')
        return
    write_hull(a.out, P, H, os.path.basename(a.usd), ex)
    body = open(a.out, encoding='utf-8').read()
    argstr = ' '.join(x for x in (argv if argv is not None else sys.argv[1:]))
    hdr = HEADER.format(
        args=argstr, usd=os.path.basename(a.usd), arm1=a.arm1, arm2=a.arm2,
        lx=lx if lap is not None else float('nan'), lz=lz if lap is not None else float('nan'),
        lp=lp if lap is not None else float('nan'),
        ls=np.round(size, 3).tolist() if lap is not None else '-',
        tx=top[0] if lap is not None else float('nan'), tz=top[2] if lap is not None else float('nan'),
        excl=f' (這次排除: {", ".join(ex)})' if ex else '', date=datetime.date.today().isoformat())
    with open(a.out, 'w', encoding='utf-8') as f:
        f.write(hdr + body)
    print(f'-> {a.out}')


if __name__ == '__main__':
    main()
