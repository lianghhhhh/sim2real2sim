#!/usr/bin/env python3
"""邊走邊轉 (弧線) + 原地自旋: 實體車、模擬 (PhysX / 自訂輪胎摩擦) 跑同一組指令, 跟理論比。

目的: 量化「同樣的左右輪速, 實體車轉 80~90 度、Isaac 只轉 10~20 度」, 並找出原因。

    # 1) 錄 (ROS 容器裡; 實體車或 Isaac GUI 都可以)
    #    實體車 (先切到 wheel_velocity_controller): 弧線會跑 2~3 m, 空間不夠就加 --manual,
    #    每段開始前會停下來等你按 Enter (可以先把車搬回原位)
    python3 scripts/measure_turn.py record --fb-topic /wheel_feedback --imu-topic /imu/data \\
        --manual --out car_run_data/turn_real.csv
    #    Isaac GUI (USD 吃 joint_command_isaac 要先開 actuator_model; 要測自訂摩擦就先跑
    #    scripts/isaac_tire_friction.py)
    python3 scripts/measure_turn.py record --sim --out car_run_data/turn_sim_physx.csv

    #    或不用 ROS, 直接在 docker 無頭跑 PhysX 與自訂摩擦兩種 (同時錄接觸力, 給診斷用):
    bash scripts/run_friction_diag.sh

    # 2) 算 + 畫圖 (host 上, numpy / pandas / scipy / matplotlib)
    python3 scripts/measure_turn.py analyze car_run_data/turn_real.csv car_run_data/turn_sim_physx.csv \\
        --labels 實體車 PhysX --out car_run_data/turn_compare
    python3 scripts/measure_turn.py contacts car_run_data/friction_diag/physx_contacts.csv \\
        car_run_data/friction_diag/tire_contacts.csv --labels PhysX 自訂摩擦 --out car_run_data/turn_compare

指令序列 (預設, 約 90 s 不含 --manual 的等待):
  靜止 3 s (量 gyro 零偏) -> 自旋 ±3 rad/s 各 8 s -> 弧線 7/10、10/7、3/6、6/3、9/10、0/6
  (左/右輪 rad/s) 各 6 s; 每段之後停 2.5 s。7/10 跑 6 s 就是
  `ros2 topic pub -r 50 -t 300 /joint_command ... velocity: [7, 10, 7, 10]`。

車體轉速用 IMU 姿態累積 yaw (沒有姿態就積分 gyro, 扣掉靜止時的零偏), 輪速用回授 (實際轉速)。
「穩態轉速」取每段 SETTLE 秒之後到結束前 TAIL 秒; 「整段轉角」是從這段開始到後面那段停止
結束 (含起步、滑行) 的總轉角, 對應你肉眼看到的「轉了幾度」。

理論值 (Coulomb 摩擦, 穩態): 四輪接地點滑動速度 s_i, 摩擦力 F_i = -μ N_i s_i/|s_i|,
N_i 用重心位置靜態分配; 解 (vx, vy, ω) 讓合力 = 向心力、對重心合力矩 = 0。
在這個模型裡轉速幾乎跟 μ 無關 (只有向心力那一點點), 所以理論值不用知道 μ。
另外印「不打滑」的運動學值 r·Δω / (2b): 輪子完全不滑才會有, 四輪車不可能達到。
"""
import argparse
import csv
import math
import sys
import time

from wheel_bench import JOINT_NAMES, SHORT, snap_rpm

R_WHEEL = 0.051356      # m
HALF_BASE = 0.144       # m, a: 輪心到車中心的前後距離
HALF_TRACK = 0.135      # m, b: 輪心到車中心的左右距離
CG_X = -0.028           # m, 重心在車中心後面 (kros_car.usd, 含手臂與電腦 11.7 kg)
MASS = 11.7             # kg
SETTLE = 1.5            # s, 每段開頭丟掉 (起步過渡)
TAIL = 0.3              # s
DEFAULT_ARCS = ['7:10', '10:7', '3:6', '6:3', '9:10', '0:6']
COLUMNS = (['t', 'kind', 'seg', 'seg_name', 'seg_t0', 'cmd_L', 'cmd_R']
           + [f'vel_{n}' for n in SHORT] + ['gz', 'qw', 'qx', 'qy', 'qz', 'ox', 'oy', 'oyaw'])


def build_sequence(spins=(3.0,), spin_time=8.0, arcs=DEFAULT_ARCS, arc_time=6.0, rest_time=2.5):
    """[(名稱, 秒數, 左輪, 右輪)] rad/s。逆時針 (車頂往下看) 為正。"""
    S = [('rest', 3.0, 0.0, 0.0)]
    for w in spins:
        for sgn, tag in ((1.0, 'ccw'), (-1.0, 'cw')):
            S += [(f'spin_{tag}_{w:g}', spin_time, -sgn * w, sgn * w), ('stop', rest_time, 0.0, 0.0)]
    for a in arcs:
        L, R = (float(x) for x in a.split(':'))
        S += [(f'arc_{L:g}_{R:g}', arc_time, L, R), ('stop', rest_time, 0.0, 0.0)]
    return S


def is_motion(name):
    return name.startswith(('spin_', 'arc_'))


def yaw_of(qw, qx, qy, qz):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


# ───────────────────────────────────────────────────────────── 理論
def coulomb_steady(wl, wr, r=R_WHEEL, a=HALF_BASE, b=HALF_TRACK, cg_x=CG_X, m=MASS, mu=0.5,
                   mu_lat=None):
    """Coulomb 摩擦四輪車在固定輪速下的穩態 (vx, vy, ω), 車中心的速度 (車體座標, x 前 y 左)。

    mu_lat: 側向摩擦係數 (None = 跟 mu 一樣, 等向)。"""
    import numpy as np
    from scipy.optimize import fsolve
    mu_lat = mu if mu_lat is None else mu_lat
    g = 9.81
    front = (cg_x + a) / (2 * a)                       # 前輪分到的比例
    W = [(a, b, wl, front), (a, -b, wr, front), (-a, b, wl, 1 - front), (-a, -b, wr, 1 - front)]
    eps = 1e-5

    def forces(x):
        vx, vy, om = x
        F = []
        for px, py, w, share in W:
            N = share / 2 * m * g
            sx, sy = vx - om * py - r * w, vy + om * px
            n = max(math.hypot(sx, sy), eps)
            F.append((px, py, -mu * N * sx / n, -mu_lat * N * sy / n))
        return F

    def resid(x):
        vx, vy, om = x
        F = forces(x)
        fx = sum(f[2] for f in F)
        fy = sum(f[3] for f in F)
        mz = sum((px - cg_x) * fy_ - py * fx_ for px, py, fx_, fy_ in F)
        vcg_y = vy + om * cg_x
        return [fx + m * om * vcg_y, fy - m * om * vx, mz]

    best = None
    for T0 in (0.58, 0.4, 0.9):                         # 初始猜測: 不同的等效輪距
        x0 = [r * (wl + wr) / 2, 0.0, r * (wr - wl) / T0]
        x, info, ok, _ = fsolve(resid, x0, full_output=True, xtol=1e-12)
        err = float(np.abs(resid(x)).max())
        if best is None or err < best[1]:
            best = (x, err)
    (vx, vy, om), err = best
    return dict(vx=float(vx), vy=float(vy), om=float(om), err=err)


def kinematic(wl, wr, r=R_WHEEL, b=HALF_TRACK):
    return r * (wr - wl) / (2 * b)


# ───────────────────────────────────────────────────────────── 錄資料 (ROS)
def record(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, JointState

    seq = build_sequence(args.spins, args.spin_time, args.arcs, args.arc_time, args.rest_time)
    rclpy.init()
    node = Node('measure_turn', parameter_overrides=[Parameter('use_sim_time', value=args.sim)])
    pub = node.create_publisher(JointState, args.cmd_topic, 10)
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
    f = open(args.out, 'w', newline='')
    w = csv.writer(f)
    w.writerow(COLUMNS)
    st = dict(i=-1, t0=None, cmd=(0.0, 0.0), n_fb=0, n_imu=0, n_odom=0)
    now = lambda: node.get_clock().now().nanoseconds * 1e-9

    def row(kind, vel=None, imu=None, odom=None):
        i = st['i']
        name = seq[i][0] if 0 <= i < len(seq) else 'wait'
        w.writerow([f'{now():.6f}', kind, i, name, f'{st["t0"]:.6f}' if st['t0'] is not None else '',
                    f'{st["cmd"][0]:.5f}', f'{st["cmd"][1]:.5f}']
                   + [f'{v:.5f}' for v in (vel or [math.nan] * 4)]
                   + [f'{v:.6f}' for v in (imu or [math.nan] * 5)]
                   + [f'{v:.6f}' for v in (odom or [math.nan] * 3)])

    def on_fb(msg):
        st['n_fb'] += 1
        names = list(msg.name)
        idx = [names.index(n) if n in names else None for n in JOINT_NAMES] if names else [0, 1, 2, 3]
        row('w', vel=[float(msg.velocity[k]) if k is not None and k < len(msg.velocity) else math.nan
                      for k in idx])

    def on_imu(msg):
        st['n_imu'] += 1
        q = msg.orientation
        row('i', imu=[msg.angular_velocity.z, q.w, q.x, q.y, q.z])

    def on_odom(msg):
        st['n_odom'] += 1
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        row('o', odom=[p.x, p.y, yaw_of(q.w, q.x, q.y, q.z)])

    node.create_subscription(JointState, args.fb_topic, on_fb, qos)
    node.create_subscription(Imu, args.imu_topic, on_imu, qos)
    if args.odom_topic:
        node.create_subscription(Odometry, args.odom_topic, on_odom, qos)

    def send(left, right):
        m = JointState()
        m.header.stamp = node.get_clock().now().to_msg()
        m.name = list(JOINT_NAMES)
        m.velocity = [snap_rpm(v, args.rpm_step) for v in (left, right, left, right)]   # FL FR RL RR
        pub.publish(m)

    def run_for(dur, left, right):
        """發 dur 秒 (節點時間) 的指令, 同時收資料。"""
        t_start = now()
        t_next = t_start
        while rclpy.ok() and now() - t_start < dur:
            if now() >= t_next:
                send(left, right)
                t_next += 1.0 / args.rate
            rclpy.spin_once(node, timeout_sec=0.002)

    total = sum(s[1] for s in seq)
    log = node.get_logger()
    log.info(f'{len(seq)} 段, 約 {total:.0f} 秒。指令 {args.cmd_topic}, 輪速 {args.fb_topic}, '
             f'IMU {args.imu_topic}, odom {args.odom_topic or "(不錄)"}, 模擬時間 {args.sim}')
    try:
        t_warn = time.time()
        while rclpy.ok() and (st['n_fb'] == 0 or st['n_imu'] == 0 or now() <= 0.0):
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.time() - t_warn > 2.0:
                log.warn(f'等回授: {args.fb_topic} {st["n_fb"]} 筆, {args.imu_topic} {st["n_imu"]} 筆')
                t_warn = time.time()
        for i, (name, dur, left, right) in enumerate(seq):
            if args.manual and is_motion(name):
                run_for(0.5, 0.0, 0.0)
                f.flush()
                input(f'\n[{i + 1}/{len(seq)}] 下一段 {name} (左 {left:g} / 右 {right:g} rad/s, {dur:g} s)。'
                      f'車子擺好、周圍淨空後按 Enter ...')
            st['i'], st['t0'] = i, now()
            st['cmd'] = (snap_rpm(left, args.rpm_step), snap_rpm(right, args.rpm_step))
            log.info(f'[{i + 1}/{len(seq)}] {name}')
            run_for(dur, left, right)
        st['cmd'] = (0.0, 0.0)
        run_for(1.0, 0.0, 0.0)
        log.info(f'完成 -> {args.out}')
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            try:
                send(0.0, 0.0)
            except Exception:
                pass
        f.close()
        node.destroy_node()
        rclpy.shutdown()


# ───────────────────────────────────────────────────────────── 分析
def load(path):
    """-> (DataFrame, 每列的 yaw (rad, 已 unwrap), 來源說明)。同一列有姿態 / 輪速 / odom 的都收。"""
    import numpy as np
    import pandas as pd
    d = pd.read_csv(path)
    d = d[d.seg >= 0].sort_values('t').reset_index(drop=True)
    I = d[d[['qw', 'qx', 'qy', 'qz']].notna().all(axis=1) | d.gz.notna()].copy()
    q = I[['qw', 'qx', 'qy', 'qz']].to_numpy(float)
    has_q = bool(np.isfinite(q).all() and (np.linalg.norm(q, axis=1) > 0.5).mean() > 0.9)
    if has_q:
        I['yaw'] = np.unwrap([yaw_of(*r) for r in q])
        src = 'IMU 姿態'
    else:
        rest = I[I.seg_name == 'rest']
        bias = float(rest.gz.iloc[len(rest) // 3:].mean()) if len(rest) > 10 else 0.0
        t = I.t.to_numpy(float)
        g = I.gz.to_numpy(float) - bias
        I['yaw'] = np.r_[0.0, np.cumsum(0.5 * (g[1:] + g[:-1]) * np.diff(t))]
        src = f'gyro 積分 (零偏 {bias:+.4f} rad/s)'
    return d, I, src


def analyze_file(path, mu=0.5):
    import numpy as np
    d, I, src = load(path)
    W = d[d.vel_FL.notna()]
    O = d[d.ox.notna()]
    segs = d.groupby('seg').agg(name=('seg_name', 'first'), t0=('seg_t0', 'first'), t1=('t', 'max'),
                                cmd_L=('cmd_L', 'median'), cmd_R=('cmd_R', 'median')).reset_index()
    rows = []
    for k, s in segs.iterrows():
        if not is_motion(s['name']):
            continue
        t0, t1 = float(s.t0), float(s.t1)
        nxt = segs.iloc[k + 1] if k + 1 < len(segs) else None
        t_end = float(nxt.t1) if nxt is not None and nxt['name'] == 'stop' else t1
        win = lambda x: x[(x.t >= t0 + SETTLE) & (x.t <= t1 - TAIL)]
        w, i, o = win(W), win(I), win(O)
        if len(w) < 10 or len(i) < 10:
            continue
        wl = float(w[['vel_FL', 'vel_RL']].to_numpy(float).mean())
        wr = float(w[['vel_FR', 'vel_RR']].to_numpy(float).mean())
        rate = float(i.yaw.iloc[-1] - i.yaw.iloc[0]) / float(i.t.iloc[-1] - i.t.iloc[0])
        whole = I[(I.t >= t0) & (I.t <= t_end)]
        angle = math.degrees(float(whole.yaw.iloc[-1] - whole.yaw.iloc[0])) if len(whole) > 1 else math.nan
        th = coulomb_steady(wl, wr, mu=mu)
        thc = coulomb_steady(float(s.cmd_L), float(s.cmd_R), mu=mu)
        v = math.nan
        if len(o) > 10:
            dt = float(o.t.iloc[-1] - o.t.iloc[0])
            v = float(np.hypot(np.diff(o.ox), np.diff(o.oy)).sum()) / dt     # 路徑長 / 時間
        rows.append(dict(file=path, name=s['name'], cmd_L=float(s.cmd_L), cmd_R=float(s.cmd_R),
                         wl=wl, wr=wr, rate=rate, theory=th['om'], theory_cmd=thc['om'],
                         kin=kinematic(wl, wr), ratio=rate / th['om'] if abs(th['om']) > 1e-3 else math.nan,
                         angle=angle, angle_theory_cmd=math.nan, v=v, v_theory=th['vx'],
                         T=R_WHEEL * (wr - wl) / rate if abs(rate) > 1e-3 else math.nan,
                         dur=t1 - t0))
    return rows, src, I, segs


def analyze(args):
    import pandas as pd
    labels = args.labels or [p.rsplit('/', 1)[-1].rsplit('.', 1)[0] for p in args.files]
    if len(labels) != len(args.files):
        sys.exit('--labels 數量要跟檔案一樣')
    allrows, traces = [], {}
    for path, lab in zip(args.files, labels):
        rows, src, I, segs = analyze_file(path, args.mu)
        traces[lab] = (I, segs)
        print(f'\n== {lab}  ({path}, 車體轉速來源: {src})')
        print('  段落          實際輪速 左/右     穩態轉速 rad/s   Coulomb理論  實際/理論   不打滑   '
              '整段轉角   前進 m/s (理論)')
        for r in rows:
            r['label'] = lab
            print(f'  {r["name"]:12s} {r["wl"]:+6.2f}/{r["wr"]:+6.2f}    {r["rate"]:+8.3f}       '
                  f'{r["theory"]:+7.3f}     {r["ratio"]:6.2f}    {r["kin"]:+6.3f}   {r["angle"]:+7.1f}°   '
                  + (f'{r["v"]:.3f} ({r["v_theory"]:.3f})' if math.isfinite(r['v']) else f'— ({r["v_theory"]:.3f})'))
        allrows += rows
    if not allrows:
        sys.exit('沒有可用的段落 (回授或 IMU 是空的?)')
    df = pd.DataFrame(allrows)
    if len(labels) > 1:
        print('\n== 比較: 每段的「實際 / 理論」 (1.00 = 跟 Coulomb 理論一樣; 原地自旋看 T_eff)')
        pv = df.pivot_table(index='name', columns='label', values='ratio', sort=False)[labels]
        print(pv.round(2).to_string())
        print('\n== 比較: 整段轉角 (度)')
        print(df.pivot_table(index='name', columns='label', values='angle', sort=False)[labels]
              .round(1).to_string())
    if args.out:
        df.to_csv(args.out + '_turn.csv', index=False)
        plot_turn(df, traces, labels, args.out + '_turn.png', args.focus)
        print(f'\n寫出 {args.out}_turn.csv, {args.out}_turn.png')


# 畫圖: 淺色背景, 類別色固定順序 (dataviz 預設色盤前三格, 全部兩兩可分)
SERIES = ['#2a78d6', '#eb6834', '#1baf7a', '#6250d6']
INK, INK2, GRID = '#0b0b0b', '#52514e', '#e4e3df'


def color_of(label, k):
    """同一個對象在每張圖都同色: 實體車 藍、PhysX 橘、自訂摩擦 綠, 其他照順序。"""
    for key, c in (('實體', SERIES[0]), ('real', SERIES[0]), ('PhysX', SERIES[1]), ('physx', SERIES[1]),
                   ('自訂', SERIES[2]), ('tire', SERIES[2])):
        if key in label:
            return c
    return SERIES[k % len(SERIES)]


def _style(ax):
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2)


def _font():
    import matplotlib
    from matplotlib import font_manager
    for name in ('Noto Sans CJK TC', 'Noto Sans CJK JP', 'Noto Sans CJK SC', 'WenQuanYi Zen Hei',
                 'AR PL UMing TW', 'Droid Sans Fallback'):
        if any(f.name == name for f in font_manager.fontManager.ttflist):
            matplotlib.rcParams['font.family'] = [name, 'DejaVu Sans']
            break
    matplotlib.rcParams['axes.unicode_minus'] = False


def plot_turn(df, traces, labels, out, focus):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    _font()
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(14, 5.2), gridspec_kw=dict(width_ratios=[1, 1.5]))
    fig.patch.set_facecolor('white')
    # 左: focus 那一段的轉角 vs 時間
    th_rate = None
    for k, lab in enumerate(labels):
        I, segs = traces[lab]
        s = segs[segs['name'] == focus]
        if s.empty:
            continue
        idx = s.index[0]
        t0 = float(s.t0.iloc[0])
        nxt = segs.loc[idx + 1] if idx + 1 in segs.index else None
        t_end = float(nxt.t1) if nxt is not None and nxt['name'] == 'stop' else float(s.t1.iloc[0])
        g = I[(I.t >= t0) & (I.t <= t_end)]
        a1.plot(g.t - t0, np.degrees(g.yaw - g.yaw.iloc[0]), color=color_of(lab, k), lw=2, label=lab)
        if th_rate is None:
            th_rate = coulomb_steady(float(s.cmd_L.iloc[0]), float(s.cmd_R.iloc[0]))['om']
            dur = float(s.t1.iloc[0]) - t0
    if th_rate is not None:
        tt = np.linspace(0, dur, 50)
        a1.plot(tt, np.degrees(th_rate * tt), color=INK, lw=1.2, ls='--', label='Coulomb 理論 (穩態)')
        a1.axvline(dur, color=INK2, lw=0.8, ls=':')
        a1.text(dur, a1.get_ylim()[1] * 0.02, ' 指令停止', color=INK2, fontsize=9, va='bottom')
    a1.set_xlabel('時間 (s)', color=INK)
    a1.set_ylabel('車體轉角 (度)', color=INK)
    L, R = focus.split('_')[1:]
    a1.set_title(f'左 {L} / 右 {R} rad/s 跑 6 s: 車子轉了幾度', color=INK, loc='left')
    a1.legend(frameon=False)
    _style(a1)
    # 右: 每段的 實際 / 理論
    names = list(dict.fromkeys(df.name))
    x = np.arange(len(names))
    n = len(labels)
    wbar = 0.8 / n
    for k, lab in enumerate(labels):
        sub = df[df.label == lab].set_index('name')
        y = [sub.ratio.get(nm, np.nan) for nm in names]
        a2.bar(x + (k - (n - 1) / 2) * wbar, y, wbar - 0.03, color=color_of(lab, k), label=lab,
               edgecolor='white', linewidth=1)
    a2.axhline(1.0, color=INK, lw=1.2, ls='--', label='Coulomb 理論')
    a2.set_ylim(0, max(1.0, float(np.nanmax(df.ratio))) * 1.22)
    a2.set_xticks(x, [nm.replace('spin_', '自旋 ').replace('arc_', '弧線 ').replace('_', '/', 2)
                      .replace('自旋 ccw/', '自旋 逆 ').replace('自旋 cw/', '自旋 順 ') for nm in names],
                  rotation=0, fontsize=9)
    a2.set_ylabel('穩態車體轉速 實際 / 理論', color=INK)
    a2.set_title('每段的轉速跟理論比 (1 = 一樣)', color=INK, loc='left')
    a2.legend(frameon=False, ncol=n + 1, loc='upper left')
    _style(a2)
    fig.tight_layout()
    fig.savefig(out, dpi=140)


# ───────────────────────────────────────────────────────────── 接觸力診斷
def contacts(args):
    import numpy as np
    import pandas as pd
    labels = args.labels or [p.rsplit('/', 1)[-1].rsplit('.', 1)[0] for p in args.files]
    allstats, data = [], {}
    for path, lab in zip(args.files, labels):
        d = pd.read_csv(path)
        data[lab] = d
        print(f'\n== {lab}  ({path})')
        print('  段落          輪   載重 N 平均 (最小~最大, 標準差)   |F|/μN   摩擦 vs 滑動 夾角   '
              '側向力 (側滑<1cm/s 時)')
        for name, g0 in d.groupby('seg_name', sort=False):
            if not is_motion(name):
                continue
            t0 = g0.t.min()
            g0 = g0[(g0.t >= t0 + SETTLE) & (g0.t <= g0.t.max() - TAIL)]
            for wh, g in g0.groupby('wheel', sort=False):
                N = g.N.to_numpy(float)
                fx, fy = g.fx.to_numpy(float), g.fy.to_numpy(float)
                sx, sy = g.sx.to_numpy(float), g.sy.to_numpy(float)
                ff, ss = np.hypot(fx, fy), np.hypot(sx, sy)
                ok = (ss > 2e-3) & (ff > 1e-2)
                cosang = -(fx * sx + fy * sy)[ok] / (ff * ss)[ok]
                ang = np.degrees(np.arccos(np.clip(cosang, -1, 1)))
                stick = np.abs(sy) < 0.01
                lat = float(np.abs(fy[stick]).mean()) if stick.any() else math.nan
                loaded = N > 2.0                    # 幾乎離地的那幾步不算 (除以 ~0)
                st = dict(label=lab, seg=name, wheel=wh, N=N.mean(), Nmin=N.min(), Nmax=N.max(), Nstd=N.std(),
                          mu_ratio=float(np.mean(ff[loaded] / N[loaded]) / args.mu) if loaded.any() else math.nan,
                          lift=float((~loaded).mean()),
                          angle=float(np.median(ang)) if ok.any() else math.nan,
                          angle90=float(np.percentile(ang, 90)) if ok.any() else math.nan,
                          lat_stick=lat, stick_frac=float(stick.mean()))
                allstats.append(st)
                print(f'  {name:12s} {wh}   {st["N"]:6.1f} ({st["Nmin"]:5.1f}~{st["Nmax"]:5.1f}, '
                      f'{st["Nstd"]:4.1f})' + (f' 離地{100 * st["lift"]:2.0f}%' if st['lift'] > 0.005 else '       ')
                      + f' {st["mu_ratio"]:5.2f}     {st["angle"]:5.1f}° (90%: '
                      f'{st["angle90"]:5.1f}°)    ' + (f'{lat:5.2f} N ({100 * st["stick_frac"]:.0f}% 時間)'
                                                    if math.isfinite(lat) else '—'))
    df = pd.DataFrame(allstats)
    print('\n看法: 載重的標準差大 = 每個輪子分到的力在跳 (靜不定); |F|/μN > 1 = 摩擦力超過 Coulomb 上限'
          ' (PGS 兩軸分開限制, 最多 √2 = 1.41); 夾角 > 0 = 摩擦力不是正對滑動方向;'
          ' 側滑 < 1 cm/s 還有大的側向力 = 輪子被「黏住」')
    if args.out:
        df.to_csv(args.out + '_contacts.csv', index=False)
        plot_contacts(df, data, labels, args.out + '_contacts.png', args.focus)
        print(f'\n寫出 {args.out}_contacts.csv, {args.out}_contacts.png')


def plot_contacts(df, data, labels, out, focus):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    _font()
    wheels = ['FL', 'FR', 'RL', 'RR']
    n = len(labels)
    fig, axes = plt.subplots(1, n + 1, figsize=(5.2 * (n + 1), 4.6))
    fig.patch.set_facecolor('white')
    ymax = 0
    for k, lab in enumerate(labels):
        ax = axes[k]
        d = data[lab]
        g = d[d.seg_name == focus]
        t0 = g.t.min()
        same = []
        for j, wh in enumerate(wheels):
            gw = g[g.wheel == wh]
            ax.plot(gw.t - t0, gw.N, color=(INK, INK2)[j % 2], lw=1.6, ls=('-', '-', '--', '--')[j])
            # 直接在線的右端標輪子; 重疊的 (數值一樣) 合成一個標籤
            yv = float(gw.N.iloc[-60:].mean())
            hit = next((m for m in same if abs(m[0] - yv) < 1.0), None)
            if hit:
                hit[1].append(wh)
            else:
                same.append((yv, [wh]))
        tmax = float(g.t.max() - t0)
        for yv, whs in same:
            ax.text(tmax * 1.01, yv, ' = '.join(whs), color=INK, fontsize=9, va='center')
        ax.set_xlim(right=tmax * 1.16)
        ymax = max(ymax, g.N.max())
        ax.set_title(f'{lab}: 每個輪子的載重 N ({focus.replace("arc_", "弧線 ").replace("_", "/")})',
                     color=INK, loc='left', fontsize=10)
        ax.set_xlabel('時間 (s)', color=INK)
        ax.set_ylabel('正向力 (N)', color=INK)
        _style(ax)
    for ax in axes[:n]:
        ax.set_ylim(0, ymax * 1.1)
    ax = axes[n]
    sub = df[df.seg == focus]
    x = np.arange(len(wheels))
    wbar = 0.8 / n
    for k, lab in enumerate(labels):
        s = sub[sub.label == lab].set_index('wheel')
        y = [s.angle.get(w, np.nan) for w in wheels]
        xs = x + (k - (n - 1) / 2) * wbar
        ax.bar(xs, y, wbar - 0.03, color=color_of(lab, k), label=lab, edgecolor='white')
        for xi, yi in zip(xs, y):
            ax.text(xi, (yi if np.isfinite(yi) else 0) + 0.8, f'{yi:.0f}°', ha='center', va='bottom',
                    color=INK2, fontsize=8)
    ax.set_xticks(x, wheels)
    ax.set_ylabel('夾角中位數 (度)', color=INK)
    ax.set_title('摩擦力方向 vs 滑動方向的夾角 (0 = 正對)', color=INK, loc='left', fontsize=10)
    ax.legend(frameon=False)
    _style(ax)
    fig.tight_layout()
    fig.savefig(out, dpi=140)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record', help='跑指令序列並錄輪速、IMU、odom (要 ROS)')
    r.add_argument('--out', required=True)
    r.add_argument('--sim', action='store_true', help='用模擬時間 (Isaac)')
    r.add_argument('--manual', action='store_true', help='每段開始前停下來等 Enter (實體車空間不夠時)')
    r.add_argument('--cmd-topic', default='/joint_command')
    r.add_argument('--fb-topic', default='/joint_states', help='實體車: /wheel_feedback')
    r.add_argument('--imu-topic', default='/imu', help='實體車: /imu/data')
    r.add_argument('--odom-topic', default='/odom', help='位姿 (模擬 ground truth; 沒有也沒關係), 空字串 = 不錄')
    r.add_argument('--spins', type=float, nargs='*', default=[3.0], help='原地自旋輪速 rad/s')
    r.add_argument('--spin-time', type=float, default=8.0)
    r.add_argument('--arcs', nargs='*', default=DEFAULT_ARCS, help='弧線 左:右 rad/s')
    r.add_argument('--arc-time', type=float, default=6.0)
    r.add_argument('--rest-time', type=float, default=2.5)
    r.add_argument('--rate', type=float, default=50.0, help='發指令的頻率 Hz')
    r.add_argument('--rpm-step', type=float, default=1.0, help='指令量化 (rpm), 0 = 不量化')
    a = sub.add_parser('analyze', help='每段轉速 vs 理論, 多份檔案一起比, 畫圖')
    a.add_argument('files', nargs='+')
    a.add_argument('--labels', nargs='*')
    a.add_argument('--mu', type=float, default=0.5, help='只影響向心力那一點點')
    a.add_argument('--focus', default='arc_7_10', help='左圖畫哪一段')
    a.add_argument('--out', help='輸出前綴 (寫 _turn.csv / _turn.png)')
    c = sub.add_parser('contacts', help='接觸力診斷 (isaac_friction_diag.py 的 *_contacts.csv)')
    c.add_argument('files', nargs='+')
    c.add_argument('--labels', nargs='*')
    c.add_argument('--mu', type=float, default=0.5)
    c.add_argument('--focus', default='arc_7_10')
    c.add_argument('--out', help='輸出前綴 (寫 _contacts.csv / _contacts.png)')
    t = sub.add_parser('theory', help='只印 Coulomb 理論值')
    t.add_argument('arcs', nargs='*', default=['-3:3'] + DEFAULT_ARCS)
    t.add_argument('--mu', type=float, default=0.5)
    t.add_argument('--mu-lat', type=float)
    args = ap.parse_args()
    if args.cmd == 'record':
        record(args)
    elif args.cmd == 'analyze':
        analyze(args)
    elif args.cmd == 'contacts':
        contacts(args)
    else:
        print('左/右 rad/s   Coulomb 轉速 rad/s   6 s 轉角   前進 m/s   側滑 m/s   不打滑轉速   T_eff')
        for s in args.arcs:
            L, R = (float(x) for x in s.split(':'))
            th = coulomb_steady(L, R, mu=args.mu, mu_lat=args.mu_lat)
            T = R_WHEEL * (R - L) / th['om'] if abs(th['om']) > 1e-6 else math.nan
            print(f'{L:+5.1f}/{R:+5.1f}     {th["om"]:+8.3f}            {math.degrees(th["om"] * 6):+7.1f}°   '
                  f'{th["vx"]:+.3f}     {th["vy"]:+.4f}     {kinematic(L, R):+.3f}       {T:.3f}')


if __name__ == '__main__':
    sys.exit(main())
