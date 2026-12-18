#!/usr/bin/env python3
"""自訂輪胎摩擦 (scripts/isaac_tire_friction.py) 自動校正的「一步」: 比對這一輪 sim 與 real,
決定下一輪 sim 的 μ 與 lat_ratio。run_tire_calib.sh 每量完一輪 sim 就呼叫一次:

    ./scripts/tire_calib_step.py --real real_data.csv --sim sim_iter2.csv \\
        --mu 0.80 --lat 1.10 --history history.json --iter 2

最後一行輸出給 bash `eval`:

    STATUS=continue NEXT_MU=0.9213 NEXT_LAT=1.1700

STATUS:
  continue   還差超過容許誤差, 用 NEXT_* 再量一輪
  converged  預測的修正量 μ <= --tol-mu (相對) 而且 lat <= --tol-lat -> 停, NEXT_* = 最後的估計值
  retry      這一輪資料不能用 (定位壞掉 / 特徵沒資料) -> 同樣的值重量一次
  failed     換算不出來 / real 馬達飽和 / 重試次數用完
  max_iter   次數用完還沒收斂 -> NEXT_* = 歷史上量起來最接近 real 的那一輪

舊的 friction_calib_step.py (給 run_car.sh) 只解一個 μ, lat_ratio 固定; 這支兩個一起解。

────────────────────────────────────────────────────────────────────────
兩個參數各看什麼 (特徵由 estimate_friction.py 從 B1 等速原地自旋算出來)
────────────────────────────────────────────────────────────────────────
自訂摩擦的模型 (見 isaac_tire_friction.py 檔頭):
    F_x = -μ·N·s_x / |s|      F_y = -μ·k_lat·N·s_y / |s|      (k_lat = lat_ratio)

  spin_yaw_gain  車體轉速 / 輪速。Coulomb 理論下**只跟 k_lat (與前後載重) 有關, 跟 μ 無關**:
                 k_lat 1.0 -> 0.193 (T_eff 0.533 m), 1.17 -> 0.174 (0.591 m), 1.4 -> 0.155 (0.665 m)
                 -> 用它解 k_lat
  spin_torque    自旋時四輪 |扭矩| 平均 = μ·h(k_lat): 正比於 μ, 也隨 k_lat 變 (側向摩擦大,
                 滑動方向偏向前後, 縱向分量變大) -> 先解 k_lat, 再用扭矩解 μ

近似三角形的系統: k_lat 只看轉速比, μ 看扭矩 (用理論的 h(k) 把 k_lat 的影響扣掉)。

────────────────────────────────────────────────────────────────────────
更新規則
────────────────────────────────────────────────────────────────────────
* 第一輪 (只有一個點): 用 Coulomb 理論 (measure_turn.py 同一套) 的形狀
      k:  解 g_th(k_new) = g_th(k_cur) · gain_real / gain_sim
      μ:  μ_new = μ_cur · (τ_real / τ_sim) · h(k_cur) / h(k_new)
  理論只提供「形狀」(比例), 絕對值永遠以 sim 實際量到的為準, 所以理論跟 Isaac 的小差異
  (ε 區、靜摩擦、G_MAX 放大 ε) 不會變成偏差, 只是收斂慢一點。
* 兩輪以上: **割線法**, 直接在歷史上量到的 (k, gain_sim) 點上內插 / 外插 gain_real
  (real 被夾在中間的那一對優先, 點的特徵差小於 3 個 sigma 就退回更遠的點);
  μ 也一樣, 但每個歷史點的扭矩先用 h(k) 換算到這次估計的 k_lat 上再內插。
* 新值 = 目前 + gain x (估計 - 目前); μ 單步最多 max_step 倍, k_lat 單步最多 max_lat_step;
  跟之前量過的一組幾乎一樣 (在兩點之間來回跳) 時步長減半。

**馬達飽和:** real 飽和 -> failed (量不到, 把 spin_wheel_speed 調低重收 real)。
只有 sim 飽和 (μ 估太大衝過頭) -> μ 往回收 (跟最大的沒飽和 μ 取幾何平均, 沒有就 x0.6),
這一點不進割線法。

收斂 = 修正量小於容許誤差, 不是「統計上分不出差別」(後者在雜訊大時會提早停)。
解析度 (估計值的 1-sigma) 比容許誤差差時會警告: trial 不夠, 收斂判定會被雜訊左右。

另外可以單獨印理論表 (檢查用, 不需要資料):
    ./scripts/tire_calib_step.py --theory
"""
import argparse
import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from measure_turn import HALF_BASE, HALF_TRACK, MASS, R_WHEEL, CG_X  # noqa: E402

FEAT_TQ = 'spin_torque'
FEAT_G = 'spin_yaw_gain'
MAX_SAT_FRAC = 0.3            # 自旋 trial 超過這個比例馬達飽和 -> 那一邊不能用 (同 estimate_friction)
MIN_GAP = 3.0                 # 割線法兩點的特徵差至少要幾個 sigma
SLOPE_SANITY = 3.0            # 割線斜率 ÷ 理論斜率要在 [1/3, 3] 之內
THEORY_W = 4.0                # rad/s, 理論用的自旋輪速 (Coulomb 下幾乎跟輪速無關)
THEORY_MU = 0.5               # 理論的形狀用這個 μ 算 (只差向心力那一點點)


# ═══════════════════════════════════════════════════════════════════════
#  Coulomb 理論 (跟 isaac_tire_friction.py 同一個模型, 靜態載重)
# ═══════════════════════════════════════════════════════════════════════
_cache = {}


def spin_theory(k_lat, front_share=None, w=THEORY_W, mu=THEORY_MU):
    """原地自旋 (左 -w, 右 +w) 的穩態: 回傳 (車體轉速/輪速, 四輪 |扭矩| 平均 ÷ μ)。"""
    key = (round(float(k_lat), 5), None if front_share is None else round(float(front_share), 5))
    if key in _cache:
        return _cache[key]
    from scipy.optimize import fsolve
    r, a, b, m, g = R_WHEEL, HALF_BASE, HALF_TRACK, MASS, 9.81
    cg_x = CG_X if front_share is None else a * (2.0 * float(front_share) - 1.0)
    front = (cg_x + a) / (2 * a)
    W = [(a, b, -w, front), (a, -b, w, front), (-a, b, -w, 1 - front), (-a, -b, w, 1 - front)]

    def forces(x):
        vx, vy, om = x
        out = []
        for px, py, wi, share in W:
            N = share / 2 * m * g
            sx, sy = vx - om * py - r * wi, vy + om * px
            n = max(math.hypot(sx, sy), 1e-6)
            out.append((px, py, -mu * N * sx / n, -mu * k_lat * N * sy / n))
        return out

    def resid(x):
        vx, vy, om = x
        F = forces(x)
        fx = sum(f[2] for f in F)
        fy = sum(f[3] for f in F)
        mz = sum((px - cg_x) * fy_ - py * fx_ for px, py, fx_, fy_ in F)
        return [fx + m * om * (vy + om * cg_x), fy - m * om * vx, mz]

    best = None
    for T0 in (0.58, 0.45, 0.8):
        x, *_ = fsolve(resid, [0.0, 0.0, 2 * r * w / T0], full_output=True, xtol=1e-12)
        err = float(np.abs(resid(x)).max())
        if best is None or err < best[1]:
            best = (x, err)
    x = best[0]
    tau = float(np.mean([abs(r * f[2]) for f in forces(x)])) / mu
    _cache[key] = (float(x[2]) / w, tau)
    return _cache[key]


def gain_th(k, fs):
    return spin_theory(k, fs)[0]


def h_th(k, fs):
    return spin_theory(k, fs)[1]


def dlog(fn, k, fs, dk=0.01):
    return (math.log(fn(k + dk, fs)) - math.log(fn(k - dk, fs))) / (2 * dk)


def solve_k_for_gain(target, fs, lo, hi):
    """g_th(k) = target, g_th 隨 k 遞減。超出範圍就夾在邊界 (第二個回傳值 = 有沒有被夾)。"""
    glo, ghi = gain_th(lo, fs), gain_th(hi, fs)
    if target >= glo:
        return lo, True
    if target <= ghi:
        return hi, True
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if gain_th(mid, fs) > target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi), False


# ═══════════════════════════════════════════════════════════════════════
#  history / 輸出
# ═══════════════════════════════════════════════════════════════════════
def load_history(path):
    if path and os.path.exists(path):
        with open(path) as f:
            return json.load(f)
    return {'iterations': []}


def save_history(path, hist):
    if not path:
        return
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(hist, f, indent=2, ensure_ascii=False, default=float)
    os.replace(tmp, path)


def emit(status, mu, lat, reason):
    print('─' * 78)
    print(f'[calib] {status}: {reason}')
    print(f'STATUS={status} NEXT_MU={mu:.4f} NEXT_LAT={lat:.4f}')


def run_estimate(args, json_path):
    cmd = [sys.executable, os.path.join(HERE, 'estimate_friction.py'), args.sim, args.real,
           '--ref-ground-mu', str(args.mu), '--combine', 'direct',
           '--boot', str(args.boot), '--json', json_path]
    if args.source:
        cmd += ['--source', args.source]
    print('$ ' + ' '.join(cmd), flush=True)
    r = subprocess.run(cmd)
    if r.returncode != 0 or not os.path.exists(json_path):
        return None
    with open(json_path) as f:
        res = json.load(f)['results']
    return res.get(args.real) or next(iter(res.values()))


def feature(res, name):
    f = (res.get('features') or {}).get(name)
    if not (f and f.get('ref') and f.get('target')):
        return None
    return {'sim': float(f['ref']), 'real': float(f['target']),
            'log_se': float(f.get('log_se', f.get('log_sd', 0.1))),
            'n_sim': f.get('n_ref'), 'n_real': f.get('n_target')}


def usable(it):
    return it.get('status') not in ('retry',) and not it.get('saturated') and it.get('features')


# ═══════════════════════════════════════════════════════════════════════
#  割線法 (跟 friction_calib_step.py 同一套選點規則)
# ═══════════════════════════════════════════════════════════════════════
def secant(points, real, noise, expected_slope):
    """points = {參數: sim 特徵}; 回傳 (估計參數, 斜率, 說明) 或 None。

    expected_slope = 理論在這附近的斜率。量到的斜率跟它差超過 SLOPE_SANITY 倍 (或方向相反)
    就不用 —— 兩點太近時特徵差主要是雜訊, 斜率可以錯一個量級, 錯得太大會把估計值釘在
    目前的值上而被誤判成收斂。"""
    if len(points) < 2:
        return None
    items = sorted(points.items())
    p1 = min(items, key=lambda p: abs(p[1] - real))
    rest = [p for p in items if abs(p[0] - p1[0]) > 1e-6]
    if not rest:
        return None
    far = [p for p in rest if abs(p[1] - p1[1]) >= MIN_GAP * noise]
    if far:
        brack = [p for p in far if (p[1] - real) * (p1[1] - real) < 0]
        p2 = min(brack or far, key=lambda p: abs(p[0] - p1[0]))
        how = '內插' if brack else '外插'
    else:
        p2 = max(rest, key=lambda p: abs(p[1] - p1[1]))
        if abs(p2[1] - p1[1]) < noise:
            return None
        how = '外插(點距接近雜訊)'
    (x1, f1), (x2, f2) = p1, p2
    slope = (f2 - f1) / (x2 - x1)
    q = slope / expected_slope
    if not (1.0 / SLOPE_SANITY <= q <= SLOPE_SANITY):
        return None                        # 方向反了 / 差太多 = 雜訊比訊號大
    return x1 + (real - f1) / slope, slope, f'{how} ({x1:.3f}->{f1:.4f}, {x2:.3f}->{f2:.4f}; real {real:.4f})'


def estimate_lat(cur_k, fg, hist, args):
    """k_lat 的估計: 回傳 (估計, 1-sigma, 說明)。"""
    fs = args.front_share
    pts = {round(it['lat'], 6): it['features']['gain']['sim']
           for it in hist['iterations'] if usable(it) and 'gain' in it['features']}
    pts[round(cur_k, 6)] = fg['sim']
    noise = fg['real'] * fg['log_se']
    s = secant(pts, fg['real'], noise, expected_slope=fg['sim'] * dlog(gain_th, cur_k, fs))
    if s is not None:
        est, slope, how = s
        sigma = noise / abs(slope)
        return est, sigma, '割線 ' + how
    target = gain_th(cur_k, fs) * fg['real'] / fg['sim']
    est, clipped = solve_k_for_gain(target, fs, args.lat_min, args.lat_max)
    sigma = fg['log_se'] / abs(dlog(gain_th, est, fs))
    how = f'理論換算 (轉速比 real/sim {fg["real"] / fg["sim"]:.4f})'
    if clipped:
        how += f' !! 超出 [{args.lat_min:g}, {args.lat_max:g}], 夾在邊界'
    return est, sigma, how


def estimate_mu(cur_mu, cur_k, k_est, k_sig, ft, hist, args):
    """μ 的估計: 每個點的扭矩先用 h(k) 換算到 k_est, 再割線 / 比例。回傳 (估計, 1-sigma, 說明)。"""
    fs = args.front_share
    h_new = h_th(k_est, fs)
    pts = {}
    for it in hist['iterations']:
        if usable(it) and 'torque' in it['features']:
            pts[round(it['mu'], 6)] = it['features']['torque']['sim'] * h_new / h_th(it['lat'], fs)
    pts[round(cur_mu, 6)] = ft['sim'] * h_new / h_th(cur_k, fs)
    noise = ft['real'] * ft['log_se']
    k_part = abs(dlog(h_th, k_est, fs)) * k_sig        # k_lat 的不確定度傳到 μ (相對)
    s = secant(pts, ft['real'], noise, expected_slope=pts[round(cur_mu, 6)] / cur_mu)
    if s is not None:
        est, slope, how = s
        sigma = math.hypot(noise / slope, est * k_part)
        return est, sigma, '割線 ' + how
    est = cur_mu * ft['real'] / pts[round(cur_mu, 6)]
    sigma = est * math.hypot(ft['log_se'], k_part)
    return est, sigma, (f'比例換算 (扭矩比 real/sim {ft["real"] / ft["sim"]:.4f}, '
                        f'h(k) 修正 x{h_th(cur_k, fs) / h_new:.4f})')


def distance(it, args):
    """這一輪 sim 離 real 多遠 (換算成「幾個容許誤差」)。"""
    f = it.get('features') or {}
    if 'torque' not in f or 'gain' not in f:
        return float('inf')
    dt = math.log(f['torque']['sim'] / f['torque']['real']) / args.tol_mu
    dg = (math.log(f['gain']['sim'] / f['gain']['real'])
          / abs(dlog(gain_th, it['lat'], args.front_share)) / args.tol_lat)
    return math.hypot(dt, dg)


# ═══════════════════════════════════════════════════════════════════════
def print_theory(fs):
    print(f'Coulomb 理論, 原地自旋 (前輪載重比例 {"依重心 CG_X %.3f" % CG_X if fs is None else fs}):')
    print(f'  {"k_lat":>6} {"轉速/輪速":>10} {"T_eff [m]":>10} {"扭矩/μ [N·m]":>14}')
    for k in (0.6, 0.8, 1.0, 1.1, 1.17, 1.3, 1.5, 2.0):
        g, h = spin_theory(k, fs)
        print(f'  {k:>6.2f} {g:>10.4f} {2 * R_WHEEL / g:>10.4f} {h:>14.4f}')
    print('  扭矩 = μ x 上表最後一欄 (μ 0.35 -> x0.35)。轉速比跟 μ 無關。')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--real', help='real 的 CSV (目標)')
    ap.add_argument('--sim', help='這一輪 sim 的 CSV')
    ap.add_argument('--mu', type=float, help='這一輪 sim 的 μ')
    ap.add_argument('--lat', type=float, help='這一輪 sim 的 lat_ratio (側/縱)')
    ap.add_argument('--front-share', type=float, default=None,
                    help='前輪載重比例 (sim 用的那個; 預設 = 依 USD 重心, 跟 isaac_tire_friction.py 一樣)')
    ap.add_argument('--iter', type=int, default=0, help='第幾輪 (從 0 開始)')
    ap.add_argument('--history', help='歷史紀錄 JSON (跨輪累積)')
    ap.add_argument('--tol-mu', type=float, default=0.05, help='μ 收斂容許誤差 (相對, 0.05 = 5%%)')
    ap.add_argument('--tol-lat', type=float, default=0.03, help='lat_ratio 收斂容許誤差 (絕對)')
    ap.add_argument('--max-iter', type=int, default=8)
    ap.add_argument('--max-retry', type=int, default=1)
    ap.add_argument('--gain', type=float, default=1.0, help='更新步長 (1 = 直接跳到估計值)')
    ap.add_argument('--max-step', type=float, default=3.0, help='μ 單步最多變成幾倍 / 幾分之一')
    ap.add_argument('--max-lat-step', type=float, default=0.5, help='lat_ratio 單步最多變多少')
    ap.add_argument('--mu-min', type=float, default=0.05)
    ap.add_argument('--mu-max', type=float, default=2.0)
    ap.add_argument('--lat-min', type=float, default=0.3)
    ap.add_argument('--lat-max', type=float, default=3.0)
    ap.add_argument('--source', default=None, help='傳給 estimate_friction 的 --source')
    ap.add_argument('--boot', type=int, default=1000)
    ap.add_argument('--theory', action='store_true', help='只印理論表')
    args = ap.parse_args()

    if args.theory:
        return print_theory(args.front_share)
    for need in ('real', 'sim', 'mu', 'lat'):
        if getattr(args, need) is None:
            ap.error(f'--{need} 是必要的 (或用 --theory)')

    hist = load_history(args.history)
    json_path = os.path.splitext(args.sim)[0] + '_vs_real.json'
    entry = {'iter': args.iter, 'sim_csv': args.sim, 'mu': args.mu, 'lat': args.lat,
             'front_share': args.front_share}
    retries = sum(1 for it in hist['iterations']
                  if it['mu'] == args.mu and it['lat'] == args.lat and it.get('status') == 'retry')

    def finish(status, mu, lat, reason):
        entry.update(status=status, next_mu=mu, next_lat=lat, reason=reason)
        hist['iterations'].append(entry)
        save_history(args.history, hist)
        emit(status, mu, lat, reason)

    def retry_or_fail(reason):
        if retries < args.max_retry:
            finish('retry', args.mu, args.lat, reason + ' -> 同樣的值重量一次')
        else:
            finish('failed', args.mu, args.lat, reason + f' (已重試 {retries} 次)')

    res = run_estimate(args, json_path)
    if res is None:
        return retry_or_fail('estimate_friction 執行失敗')

    lq = res.get('loc_quality') or {}
    bad = [k for k, v in lq.items() if v and v.get('bad')]
    if bad:
        return retry_or_fail('收資料時定位壞掉 (' + ', '.join(
            f'{"sim" if k == "ref" else "real"}: {lq[k]["message"]}' for k in bad) + ')')

    motor = res.get('motor') or {}
    for side, tag in (('ref', 'sim'), ('target', 'real')):
        m = motor.get(side) or {}
        if m.get('spin_trials') and m.get('no_effort') == m.get('spin_trials'):
            return finish('failed', args.mu, args.lat,
                          f'{tag} 沒有輪子扭矩回授 (*_effort 全是 NaN)。模擬看 /joint_states 的 effort; '
                          '實體車給 wheel_feedback_topic:=/wheel_feedback')
        if m.get('effort_zero'):
            return finish('failed', args.mu, args.lat, f'{tag} 的輪子扭矩回授全是 0 (發布端沒填 effort)')

    sat = {tag: (motor.get(side) or {}).get('sat_frac', 0.0) > MAX_SAT_FRAC
           for side, tag in (('ref', 'sim'), ('target', 'real'))}
    if sat['real']:
        m = motor.get('target') or {}
        return finish('failed', args.mu, args.lat,
                      f'real 有 {m.get("saturated")} 趟自旋馬達飽和: 量到的是馬達上限不是摩擦力。'
                      '把 --spin-wheel-speed 調低重收 real (sim 會跟著用同一個值)'
                      + ('; 連最低檔都飽和 = 超出這台車量得到的範圍 (自訂摩擦 μ 上限約 1.2~1.4)'
                         if m.get('out_of_range') else ''))

    ft, fg = feature(res, FEAT_TQ), feature(res, FEAT_G)
    entry['features'] = {k: v for k, v in (('torque', ft), ('gain', fg)) if v}
    if ft is None or fg is None:
        return retry_or_fail('B1 自旋沒有資料 (spin_torque / spin_yaw_gain 缺一個)')
    fs = args.front_share
    print(f'[calib] 扭矩 sim {ft["sim"]:.4f} / real {ft["real"]:.4f} N·m (比值 {ft["real"] / ft["sim"]:.4f}, '
          f'±{100 * ft["log_se"]:.1f}%);  轉速/輪速 sim {fg["sim"]:.4f} / real {fg["real"]:.4f} '
          f'(T_eff {2 * R_WHEEL / fg["sim"]:.3f} / {2 * R_WHEEL / fg["real"]:.3f} m, ±{100 * fg["log_se"]:.1f}%)')
    print(f'[calib] 理論 (k_lat {args.lat:g}): 轉速/輪速 {gain_th(args.lat, fs):.4f}, '
          f'扭矩 {args.mu * h_th(args.lat, fs):.4f} N·m  (sim 實測 / 理論: '
          f'{fg["sim"] / gain_th(args.lat, fs):.3f}, {ft["sim"] / (args.mu * h_th(args.lat, fs)):.3f})')

    if sat['sim']:
        entry['saturated'] = True
        ok = [it['mu'] for it in hist['iterations'] if usable(it)]
        nxt = math.sqrt(args.mu * max(ok)) if ok and max(ok) < args.mu else 0.6 * args.mu
        nxt = max(nxt, args.mu_min)
        if args.iter + 1 >= args.max_iter:
            cands = [it for it in hist['iterations'] if usable(it)]
            if not cands:
                return finish('failed', args.mu, args.lat, 'sim 馬達飽和, 而且次數用完, 沒有可用的一輪')
            best = min(cands, key=lambda it: distance(it, args))
            return finish('max_iter', best['mu'], best['lat'],
                          f'sim 馬達飽和而且次數用完; 用最接近 real 的第 {best["iter"]} 輪')
        return finish('continue', nxt, args.lat,
                      f'sim 有 {(motor.get("ref") or {}).get("saturated")} 趟自旋馬達飽和 (μ {args.mu:g} 太大), '
                      f'這一點不用; μ 往回收到 {nxt:.3f}, lat 不變')

    k_est, k_sig, k_how = estimate_lat(args.lat, fg, hist, args)
    mu_est, mu_sig, mu_how = estimate_mu(args.mu, args.lat, k_est, k_sig, ft, hist, args)
    entry['estimate'] = {'lat': {'value': k_est, 'sigma': k_sig, 'how': k_how},
                         'mu': {'value': mu_est, 'sigma': mu_sig, 'how': mu_how}}
    print(f'[calib] lat_ratio: 目前 {args.lat:.3f}, 估計 {k_est:.3f} ± {k_sig:.3f}  [{k_how}]')
    print(f'[calib] μ:         目前 {args.mu:.3f}, 估計 {mu_est:.3f} ± {mu_sig:.3f}  [{mu_how}]')
    if k_sig > args.tol_lat:
        print(f'[calib]   ! lat_ratio 的解析度 ±{k_sig:.3f} 比容許誤差 {args.tol_lat:g} 差 —— '
              '收斂判定會被雜訊左右, 要更準得加 trial')
    if mu_sig > args.tol_mu * mu_est:
        print(f'[calib]   ! μ 的解析度 ±{mu_sig:.3f} 比容許誤差 {args.tol_mu * mu_est:.3f} 差')

    d_mu, d_k = mu_est - args.mu, k_est - args.lat
    if abs(d_mu) <= args.tol_mu * args.mu and abs(d_k) <= args.tol_lat:
        return finish('converged', mu_est, k_est,
                      f'修正量 μ {d_mu:+.3f} (<= {100 * args.tol_mu:g}%), lat {d_k:+.3f} (<= {args.tol_lat:g}): '
                      f'μ {args.mu:.3f} -> {mu_est:.3f}, lat {args.lat:.3f} -> {k_est:.3f}')

    new_mu = args.mu + args.gain * d_mu
    new_mu = min(max(new_mu, args.mu / args.max_step, args.mu_min), args.mu * args.max_step, args.mu_max)
    new_k = args.lat + args.gain * d_k
    new_k = min(max(new_k, args.lat - args.max_lat_step, args.lat_min), args.lat + args.max_lat_step,
                args.lat_max)
    desc = f'μ {args.mu:.3f} -> {new_mu:.3f}, lat {args.lat:.3f} -> {new_k:.3f}'

    if args.iter + 1 >= args.max_iter:
        cands = [it for it in hist['iterations'] if usable(it)] + [entry]
        best = min(cands, key=lambda it: distance(it, args))
        return finish('max_iter', best['mu'], best['lat'],
                      f'{args.max_iter} 輪還沒收斂 (下一步本來是 {desc}); 用量起來最接近 real 的'
                      f'第 {best["iter"]} 輪 (μ {best["mu"]:.3f}, lat {best["lat"]:.3f})')

    for it in hist['iterations']:
        if (it.get('status') != 'retry' and abs(it['mu'] - new_mu) < 0.01 * new_mu
                and abs(it['lat'] - new_k) < 0.005):
            new_mu, new_k = 0.5 * (new_mu + args.mu), 0.5 * (new_k + args.lat)
            desc = (f'μ {args.mu:.3f} -> {new_mu:.3f}, lat {args.lat:.3f} -> {new_k:.3f} '
                    f'(跟第 {it["iter"]} 輪幾乎一樣, 步長減半)')
            break
    finish('continue', new_mu, new_k, desc)


if __name__ == '__main__':
    main()
