#!/usr/bin/env python3
"""在目前開著的 Isaac stage 裡生成天花板環境相機: Raspberry Pi GS 相機 (IMX296) + Kowa LM4NCL。

用法 (Isaac GUI):
    Window > Script Editor > File > Open 這支檔案 > 改下面的 ROOM_* / CAMERAS > Run (Ctrl+Enter)
或開 Isaac 時直接帶:
    ~/isaac-sim/isaac-sim.sh --exec "scripts/spawn_env_camera.py"

每顆相機會生成:
    /World/EnvCameras/<name>            相機 (內參 + 鏡頭畸變照實機), 固定在世界座標, 不跟車子動
    /World/EnvCameras/<name>_footprint  地面上的涵蓋範圍框 (畫在 FOOTPRINT_Z 高度)
並另開一個 viewport 視窗看那顆相機的畫面。同名的會先刪掉再生成, 改參數重跑一次就好。

**只改記憶體裡的 stage, 不會存檔。** 要留下來請 File > Save As 存成新檔,
不要存回 kros_car.usd。

相機座標: USD 相機朝自己的 -Z 看、畫面上方是 +Y。tilt_deg = 0 是正朝下;
toward_deg 是「畫面上方」朝向的世界方向 (從 +X 逆時針, 度),
tilt_deg > 0 就是往那個方向斜著看。
"""
import math

import numpy as np
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

# ---- 房間: 中心在世界原點, 長邊沿 X (跟 kros_car_no_room.usd 的 /World/Room 一樣) ----
ROOM_LENGTH = 9.87      # X 方向內部淨長 (m)
ROOM_WIDTH = 6.78       # Y 方向內部淨寬 (m)
CEILING_Z = 2.8         # 天花板高度 (m)
MOUNT_DROP = 0.05       # 相機光心在天花板下多少 (m): 支架 + 機身
EDGE_MARGIN = 0.10      # FOOTPRINT_Z 平面上涵蓋範圍至少超出牆面多少 (m), 吃掉安裝角度誤差
# 相鄰兩顆在 FOOTPRINT_Z 平面上至少重疊多少 (m)。>= 車的對角線 (42 x 28 cm -> 0.51 m),
# 車不管朝哪、停在哪, 至少有一顆拍得到整台車, YOLO 框不會被畫面邊緣切掉
MIN_OVERLAP = 0.51

# ---- 要生成的相機 (位置是公尺, 世界座標) ----
# None = 依上面的房間自動排成朝正下方的網格 (room_grid_cameras); 要手動擺就填 list, 例如
#     [dict(name="env_cam_0", pos=(0.0, 0.0, 2.75), tilt_deg=0.0, toward_deg=90.0)]
CAMERAS = None
FOOTPRINT_Z = 0.2       # 涵蓋範圍框畫在這個高度 (m) = 車身高度, 跟 camera_ground.yaml 的校正平面同一個意思
# 框是真的幾何, 所有相機 (包含發 /rgb 給 YOLO 的那顆) 都拍得到; 要錄資料前關掉或把 *_footprint 隱藏
DRAW_FOOTPRINT = True
# 每顆相機的框輪流用這些顏色 (RGB 0~1), 相機比顏色多就從頭再用一輪
FOOTPRINT_COLORS = [
    (1.0, 0.2, 0.1),    # 紅
    (1.0, 0.6, 0.0),    # 橘
    (1.0, 1.0, 0.0),    # 黃
    (0.2, 0.9, 0.2),    # 綠
    (0.0, 0.9, 0.9),    # 青
    (0.2, 0.4, 1.0),    # 藍
    (0.6, 0.2, 1.0),    # 紫
    (1.0, 0.3, 0.8),    # 粉紅
]
# 要開 viewport 的相機名字; True = 全部開 (8 個 1456x1088 的 RTX 視窗很吃 GPU), False = 都不開
OPEN_VIEWPORT = ("env_cam_0",)

# ---- 感光元件: Sony IMX296 (Raspberry Pi Global Shutter Camera) ----
WIDTH, HEIGHT = 1456, 1088
PIXEL_MM = 0.00345

# ---- 鏡頭: Kowa LM4NCL, f = 3.5 mm ----
# 畸變用 OpenCV fisheye (Kannala-Brandt) 模型:
#     theta_d = theta * (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8),  r = f * theta_d
# 係數是拿 Kowa 規格表的 9 個視角 (1/1.8", 1/2", 1/3" 各自的 H/V/D) 擬合的:
# 殘差最大 2.7 um, 不到 1 個像素 (3.45 um)。換算到 IMX296 是 H 80.4° x V 60.1° (D 101.4°)。
# 這是**規格表**的值, 不是實測; 買到鏡頭後拿 photo_calibrate.py 量出來的換掉。
FOCAL_MM = 3.5
FISHEYE_K = [0.15109677701674948, -0.29996467117050846, 0.20034658255926768, -0.04821741273225261]

FX = FY = FOCAL_MM / PIXEL_MM
CX, CY = WIDTH / 2.0, HEIGHT / 2.0


def _theta_from_r(r):
    """r = theta_d (正規化半徑) -> 入射角 theta。多項式在 0~80° 單調, 用查表反解。"""
    t = np.linspace(0.0, math.radians(80.0), 4001)
    t2 = t * t
    k1, k2, k3, k4 = FISHEYE_K
    td = t * (1 + k1 * t2 + k2 * t2**2 + k3 * t2**3 + k4 * t2**4)
    return np.interp(r, td, t)


def _pixel_ray_cam(u, v):
    """像素 -> 相機座標系的單位光線 (USD 相機: 朝 -Z, 上 +Y, 右 +X)。"""
    du, dv = (u - CX) / FX, (v - CY) / FY
    th = _theta_from_r(math.hypot(du, dv))
    phi = math.atan2(dv, du)
    s = math.sin(th)
    return Gf.Vec3d(s * math.cos(phi), -s * math.sin(phi), -math.cos(th))   # 影像 v 向下 = 相機 -Y


def _ground_half_extent(h):
    """朝正下方、光心離平面 h (m) 時, 畫面在平面上的內接矩形半寬 (沿影像橫向, 沿影像縱向), m。
    桶形畸變讓地面上的涵蓋框往外鼓, 每條邊取最靠內的點 (邊的中點), 保守。"""
    def ground(u, v):
        d = _pixel_ray_cam(u, v)
        return h * d[0] / -d[2], h * d[1] / -d[2]
    hu = min(abs(ground(u, v)[0]) for u in (0, WIDTH) for v in np.linspace(0, HEIGHT, 201))
    hv = min(abs(ground(u, v)[1]) for v in (0, HEIGHT) for u in np.linspace(0, WIDTH, 201))
    return hu, hv


def _grid_1d(span, half):
    """沿一個軸排: 最外兩顆的涵蓋邊剛好到 span 兩端, 中間等距, 相鄰重疊 >= MIN_OVERLAP。
    回傳 (中心座標們, 相鄰重疊 m; 只有一顆時是 inf)。"""
    w = 2 * half
    if w >= span:
        return [0.0], math.inf
    if w <= MIN_OVERLAP:
        raise ValueError(f"每顆只涵蓋 {w:.2f} m, 不到 MIN_OVERLAP = {MIN_OVERLAP} m, 排不出來")
    n = math.ceil((span - w) / (w - MIN_OVERLAP)) + 1
    step = (span - w) / (n - 1)
    return [-(span - w) / 2 + i * step for i in range(n)], w - step


def room_grid_cameras():
    """把整個房間 (外加 EDGE_MARGIN) 用朝正下方的相機鋪滿, 影像橫向沿 X 或沿 Y 挑顆數少的。
    朝正下方: 單應性最準、車不會被牆或別台車擋住、畫面各處解析度差不多。"""
    z = CEILING_Z - MOUNT_DROP
    hu, hv = _ground_half_extent(z - FOOTPRINT_Z)
    sx, sy = ROOM_LENGTH + 2 * EDGE_MARGIN, ROOM_WIDTH + 2 * EDGE_MARGIN
    best = None
    # toward 90: 畫面上方朝 +Y, 影像橫向沿 X; toward 0: 畫面上方朝 +X, 影像橫向沿 Y
    for toward, (hx, hy) in ((90.0, (hu, hv)), (0.0, (hv, hu))):
        xs, ox = _grid_1d(sx, hx)
        ys, oy = _grid_1d(sy, hy)
        key = (len(xs) * len(ys), -min(ox, oy))
        if best is None or key < best[0]:
            best = (key, toward, hx, hy, xs, ys, ox, oy)
    _, toward, hx, hy, xs, ys, ox, oy = best
    print(f"[spawn_env_camera] 房間 {ROOM_LENGTH} x {ROOM_WIDTH} m, 相機高 {z:.2f} m, "
          f"每顆在 z={FOOTPRINT_Z} 涵蓋 {2 * hx:.2f} x {2 * hy:.2f} m -> {len(xs)} x {len(ys)} = "
          f"{len(xs) * len(ys)} 顆, 相鄰重疊 X {ox:.2f} m / Y {oy:.2f} m", flush=True)
    return [dict(name=f"env_cam_{i}", pos=(x, y, z), tilt_deg=0.0, toward_deg=toward)
            for i, (y, x) in enumerate((y, x) for y in ys for x in xs)]


def _inside(x, y, poly):
    """(x, y) 陣列裡每一點在不在多邊形 poly (N x 2) 裡面, 射線法。"""
    inside = np.zeros(x.shape, bool)
    x0, y0 = poly[-1]
    for x1, y1 in poly:
        if y0 != y1:
            inside ^= ((y1 > y) != (y0 > y)) & (x < (x0 - x1) * (y - y1) / (y0 - y1) + x1)
        x0, y0 = x1, y1
    return inside


def check_coverage(polys, step=0.05):
    """房間地板在 FOOTPRINT_Z 平面上每 step (m) 取一點, 算幾成至少有一顆相機拍得到。"""
    gx = np.arange(-ROOM_LENGTH / 2, ROOM_LENGTH / 2 + 1e-9, step)
    gy = np.arange(-ROOM_WIDTH / 2, ROOM_WIDTH / 2 + 1e-9, step)
    x, y = np.meshgrid(gx, gy)
    seen = np.zeros(x.shape, bool)
    for pts in polys:
        if len(pts) >= 3:
            seen |= _inside(x, y, np.array([(p[0], p[1]) for p in pts]))
    msg = f"[spawn_env_camera] 房間地板 z={FOOTPRINT_Z} m 涵蓋率 {seen.mean() * 100:.1f}%"
    if not seen.all():
        msg += (f", 拍不到的點在 x {x[~seen].min():+.2f}~{x[~seen].max():+.2f}, "
                f"y {y[~seen].min():+.2f}~{y[~seen].max():+.2f} m 之間")
    print(msg, flush=True)
    return seen.mean()


def _parent_path():
    # 固定掛在 /World 底下, 不能用預設 prim: kros_car.usd 的預設 prim 是 /kros_car (車子本身),
    # 掛在那裡相機會跟著車子跑
    return Sdf.Path("/World/EnvCameras")


def spawn_env_camera(stage, name, pos, tilt_deg=0.0, toward_deg=90.0, color=FOOTPRINT_COLORS[0]):
    mpu = UsdGeom.GetStageMetersPerUnit(stage) or 1.0
    parent = _parent_path()
    if not stage.GetPrimAtPath(parent.GetParentPath()):
        UsdGeom.Xform.Define(stage, parent.GetParentPath())
    UsdGeom.Xform.Define(stage, parent)
    path = parent.AppendChild(name)
    if stage.GetPrimAtPath(path):
        stage.RemovePrim(path)

    cam = UsdGeom.Camera.Define(stage, path)
    # focalLength / aperture 只有比值決定視角, 這裡照 Isaac 慣例直接填 mm
    cam.CreateFocalLengthAttr(FOCAL_MM)
    cam.CreateHorizontalApertureAttr(WIDTH * PIXEL_MM)
    cam.CreateVerticalApertureAttr(HEIGHT * PIXEL_MM)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05 / mpu, 100.0 / mpu))
    cam.CreateFStopAttr(0.0)             # 關掉景深, 天花板到地面全部清楚

    # xformOpOrder = [translate, rotateZ, rotateX]: 先繞 X 斜 tilt, 再繞 Z 轉到 toward 方向
    xf = UsdGeom.Xformable(cam)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos) / mpu)
    xf.AddRotateZOp().Set(toward_deg - 90.0)
    xf.AddRotateXOp().Set(tilt_deg)

    prim = cam.GetPrim()
    prim.ApplyAPI("OmniLensDistortionOpenCvFisheyeAPI")
    pre = "omni:lensdistortion:opencvFisheye:"
    prim.CreateAttribute("omni:lensdistortion:model", Sdf.ValueTypeNames.Token).Set("opencvFisheye")
    for key, val in (("cx", CX), ("cy", CY), ("fx", FX), ("fy", FY)):
        prim.CreateAttribute(pre + key, Sdf.ValueTypeNames.Float).Set(val)
    prim.CreateAttribute(pre + "imageSize", Sdf.ValueTypeNames.Int2).Set(Gf.Vec2i(WIDTH, HEIGHT))
    for i, k in enumerate(FISHEYE_K, start=1):
        prim.CreateAttribute(pre + f"k{i}", Sdf.ValueTypeNames.Float).Set(k)

    fp_path = parent.AppendChild(f"{name}_footprint")
    if DRAW_FOOTPRINT:
        _draw_footprint(stage, fp_path, prim, mpu, color)
    elif stage.GetPrimAtPath(fp_path):
        stage.RemovePrim(fp_path)
    return path


def footprint(cam_prim, mpu, z=FOOTPRINT_Z, n=24):
    """沿影像邊框取點, 打到世界 z 平面 (m) 上的位置 (m)。打不到的 (看向地平線以上) 略過。
    相機的世界姿態直接從 stage 算, 所以掛在別的 prim 底下也對。"""
    border = ([(WIDTH * i / n, 0) for i in range(n)] + [(WIDTH, HEIGHT * i / n) for i in range(n)]
              + [(WIDTH * (n - i) / n, HEIGHT) for i in range(n)] + [(0, HEIGHT * (n - i) / n) for i in range(n)])
    m = UsdGeom.Xformable(cam_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    origin = m.ExtractTranslation() * mpu
    pts = []
    for u, v in border:
        d = m.TransformDir(_pixel_ray_cam(u, v)).GetNormalized()
        if d[2] > -1e-3:
            continue
        pts.append(origin + d * ((z - origin[2]) / d[2]))
    return pts


def _draw_footprint(stage, path, cam_prim, mpu, color):
    if stage.GetPrimAtPath(path):
        stage.RemovePrim(path)
    pts = footprint(cam_prim, mpu)
    if len(pts) < 3:
        return
    curve = UsdGeom.BasisCurves.Define(stage, path)
    curve.CreateTypeAttr(UsdGeom.Tokens.linear)
    curve.CreateWrapAttr(UsdGeom.Tokens.periodic)
    curve.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*(p / mpu)) for p in pts]))
    curve.CreateCurveVertexCountsAttr([len(pts)])
    curve.CreateWidthsAttr(Vt.FloatArray([0.03 / mpu]))
    curve.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    curve.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    print(f"[spawn_env_camera] {path.name}: z={FOOTPRINT_Z} m 平面上涵蓋 "
          f"x {min(xs):+.2f}~{max(xs):+.2f}, y {min(ys):+.2f}~{max(ys):+.2f} m", flush=True)


def open_viewport(cam_path):
    """另開一個 viewport 看這顆相機, render 解析度鎖在 1456x1088。

    畸變模型的 imageSize 是 1456x1088, render 解析度不一致的話比例和畸變都會錯。
    直接設 viewport_api.resolution 沒用: 視窗會用自己的 per-viewport 設定
    (/persistent/app/viewport/<視窗名>/Viewport0/resolution, 也就是設定選單裡那個) 蓋回 1280x720。
    所以跟選單一樣, 開視窗**之前**先寫那個設定, 開了之後再經過 viewport_widget 設一次。
    """
    import carb.settings
    from omni.kit.viewport.utility import create_viewport_window

    win_name = f"EnvCam {cam_path.name}"
    key = f"/persistent/app/viewport/{win_name}/Viewport0"
    settings = carb.settings.get_settings()
    settings.set(f"{key}/resolution", [WIDTH, HEIGHT])
    settings.set(f"{key}/resolutionScale", 1.0)

    win = create_viewport_window(name=win_name, width=WIDTH // 2, height=HEIGHT // 2 + 40, camera_path=cam_path)
    if getattr(win, "viewport_widget", None) is not None:
        win.viewport_widget.set_resolution((WIDTH, HEIGHT))
    res = win.viewport_api.full_resolution
    if res and (int(res[0]), int(res[1])) == (WIDTH, HEIGHT):
        print(f"[spawn_env_camera] {win_name} 解析度 {WIDTH}x{HEIGHT}", flush=True)
    else:
        print(f"[spawn_env_camera] !! {win_name} 解析度是 {res}, 不是 {WIDTH}x{HEIGHT};"
              f" 請從視窗左上角的設定選單 > Resolution 手動改", flush=True)
    return win


def main():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("沒有開著的 stage, 先開場景再跑這支")
    mpu = UsdGeom.GetStageMetersPerUnit(stage) or 1.0
    cameras = room_grid_cameras() if CAMERAS is None else CAMERAS
    polys = []
    for i, c in enumerate(cameras):
        path = spawn_env_camera(stage, c["name"], c["pos"], c.get("tilt_deg", 0.0), c.get("toward_deg", 90.0),
                                FOOTPRINT_COLORS[i % len(FOOTPRINT_COLORS)])
        x, y, z = c["pos"]
        print(f"[spawn_env_camera] 生成 {path} 在 ({x:+.3f}, {y:+.3f}, {z:.3f}) m, "
              f"tilt {c.get('tilt_deg', 0.0):.0f}°, toward {c.get('toward_deg', 90.0):.0f}°", flush=True)
        polys.append(footprint(stage.GetPrimAtPath(path), mpu))
        if OPEN_VIEWPORT is True or (OPEN_VIEWPORT and c["name"] in OPEN_VIEWPORT):
            open_viewport(path)
    check_coverage(polys)


if __name__ == "__main__":
    main()
