#!/usr/bin/env python3
"""Gazebo 批次 → 和對照台同一套指標：gz_metrics.py <批次名> OUT.jsonl
讀 results/<批次>/*.csv 指到的錄檔，只取「第一次規劃 → 到達（沒到達＝全程）」，用模擬時間重排成 20 Hz。
指標函式直接取自 lockstep.py（同一段程式碼）；車身、行人位置都是 Gazebo 真值；靜物＝地圖＋未知方盒（analyze.py 同一個函式）。
輸出欄位同 lockstep.py，可直接餵 report.py。已算過的案例跳過（可在批次跑到一半時先看）。"""
import ast
import csv
import glob
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EVAL = os.path.dirname(HERE)
sys.path.insert(0, EVAL)
DT = 0.05
LOC = {}                                                               # 最近一趟的定位誤差


def bench_metrics():
    """只取 lockstep.py 的 swings、crossings、metrics 三個函式（不 import 整支：它會換掉 rclpy）。"""
    tr = ast.parse(open(os.path.join(HERE, 'lockstep.py')).read())
    tr.body = [n for n in tr.body if isinstance(n, ast.FunctionDef) and n.name in ('swings', 'crossings', 'metrics')]
    ns = dict(np=np, math=math, DT=DT, R_ROB=0.30)
    exec(compile(tr, 'lockstep.py', 'exec'), ns)
    return ns['metrics']


def read(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path
    from std_msgs.msg import Float32, Float32MultiArray
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    od, mv, sh, st, plan0, goal, tru, est = [], {}, [], [], None, None, [], []
    while r.has_next():
        tp, d, ns = r.read_next()
        w = ns * 1e-9
        if tp == '/odom':
            m = deserialize_message(d, Odometry)
            p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            od.append((w, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)), v.linear.x, v.linear.y, v.angular.z))
        elif tp == '/model/omni_bot/pose':                             # 只有里程計誤差實驗（ODOM_ERR）會有：真值
            m = deserialize_message(d, PoseStamped)
            p, q = m.pose.position, m.pose.orientation
            tru.append((w, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
        elif tp == '/odometry/filtered':
            m = deserialize_message(d, Odometry)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            est.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
        elif tp.startswith('/model/dyn_obs_') and tp.endswith('/pose'):
            p = deserialize_message(d, PoseStamped).pose.position
            mv.setdefault(tp.split('/')[2], []).append((w, p.x, p.y))
        elif tp == '/shield/diag':
            sh.append((w, deserialize_message(d, Float32MultiArray).data[1]))
        elif tp == '/gmpc/solve_time_ms':
            st.append((w, deserialize_message(d, Float32).data))
        elif tp == '/plan' and plan0 is None:
            m = deserialize_message(d, Path)
            if m.poses:
                plan0, goal = w, np.array([m.poses[-1].pose.position.x, m.poses[-1].pose.position.y])
    if tru:                                                            # /odom 帶誤差 ⇒ 位姿改用真值，體速度由真值微分（0.2 s 窗）
        U = np.array(tru)
        U = U[np.r_[True, np.diff(U[:, 1]) > 0]]
        s_, a_ = U[:, 1], np.unwrap(U[:, 4])
        g = lambda z: (np.interp(s_ + 0.1, s_, z) - np.interp(s_ - 0.1, s_, z)) / np.maximum(np.minimum(s_ + 0.1, s_[-1]) - np.maximum(s_ - 0.1, s_[0]), 1e-3)   # noqa: E731
        vx, vy = g(U[:, 2]), g(U[:, 3])
        od = np.c_[U, np.cos(a_) * vx + np.sin(a_) * vy, -np.sin(a_) * vx + np.cos(a_) * vy, g(a_)]
    od = np.array(od)
    if len(est):                                                       # 定位誤差（EKF 對真值）：位置、轉向
        E, a_ = np.array(est), np.unwrap(od[:, 4])
        k = (E[:, 0] > od[0, 1] + 5.0) & (E[:, 0] < od[-1, 1])
        i_ = np.r_[True, np.diff(od[:, 1]) > 0]
        f = lambda j: np.interp(E[k, 0], od[i_, 1], a_[i_] if j == 4 else od[i_, j])   # noqa: E731
        dx, da = np.hypot(E[k, 1] - f(2), E[k, 2] - f(3)), E[k, 3] - f(4)
        da = np.degrees(np.abs(np.arctan2(np.sin(da), np.cos(da))))
        LOC.update(loc50=round(float(np.median(dx)), 3), loc95=round(float(np.percentile(dx, 95)), 3), yaw50=round(float(np.median(da)), 2), yaw95=round(float(np.percentile(da, 95)), 2)) if k.sum() > 20 else None
    return od, {k: np.array(v) for k, v in mv.items()}, np.array(sh), np.array(st), plan0, goal


def one(row, lay, seed, cfg, metrics):
    os.environ.update(BIGARENA='1', SCENE=lay, AMMR_TRAJ_FILE=f'{EVAL}/experiments/n1_scenarios/{lay}_crossing_k{seed}.yaml')
    import analyze as A
    LOC.clear()
    od, mv, sh, st, t0, goal = read(row['bag'])
    ok = row['success'] == 'True'
    t1 = t0 + float(row['arrival_time_s']) if ok else od[-1, 0]
    clr = A.load_static_clearance()                                   # 也會填好 DYN_GEOM（行人的真實外形）
    od = od[np.r_[True, np.diff(od[:, 1]) > 0]]                        # 模擬時間要遞增
    s_of = lambda w: np.interp(w, od[:, 0], od[:, 1])                  # noqa: E731  牆鐘 → 模擬時間
    s = np.arange(s_of(t0), s_of(t1), DT)
    f = lambda j: np.interp(s, od[:, 1], od[:, j])                     # noqa: E731
    x, y, yaw = f(2), f(3), np.interp(s, od[:, 1], np.unwrap(od[:, 4]))
    bx, by, wz = f(5), f(6), np.gradient(yaw, DT)                      # 角速度用姿態微分：錄到的角速度在 ±180° 會跳
    c, sn = np.cos(yaw), np.sin(yaw)
    dm = np.full(len(s), 9.9)
    trk = []
    for k, m in mv.items():
        if len(m) < 5:
            continue
        ms = s_of(m[:, 0])
        px, py = np.interp(s, ms, m[:, 1]), np.interp(s, ms, m[:, 2])
        g = A.DYN_GEOM.get(k)
        if g and g[0] == 'box':
            d = np.hypot(np.maximum(np.abs(px - x) - g[1] / 2, 0), np.maximum(np.abs(py - y) - g[2] / 2, 0))
        else:
            d = np.hypot(px - x, py - y) - (g[1] if g else 0.25)
        dm = np.minimum(dm, d - 0.30)
        q_ = lambda t, ms=ms, m=m: np.array([np.interp(t, ms, m[:, 1]), np.interp(t, ms, m[:, 2])])   # noqa: E731
        trk.append((('box', g[1] / 2, g[2] / 2) if g and g[0] == 'box' else ('cyl', g[1] if g else 0.25, 0.0)) + (lambda t, q_=q_: (q_(t), (q_(t + 0.1) - q_(t - 0.1)) / 0.2),))
    ds = np.array([clr(a, b) - 0.30 for a, b in zip(x, y)])
    H = np.c_[s, x, y, yaw, c * bx - sn * by, sn * bx + c * by, wz, dm, ds]
    o = metrics(H, ok, dict(mov=trk), goal)
    in_ = lambda z: z[(z[:, 0] >= t0) & (z[:, 0] <= t1), 1] if len(z) else np.zeros(0)   # noqa: E731
    si, sv = in_(sh), in_(st)
    o.update(fam='n1', name=lay, seed=seed, method=cfg, shield=round(float(np.mean(si > 0.5)), 3) if len(si) else 0.0,
             solve_ms=round(float(np.mean(sv)), 2) if len(sv) else None, ms50=round(float(np.median(sv)), 2) if len(sv) else 0.0, ms99=round(float(np.percentile(sv, 99)), 2) if len(sv) else 0.0,
             rtf=round(float((s_of(t1) - s_of(t0)) / (t1 - t0)), 2), T_wall=round(float(t1 - t0), 1), csv_clr=round(float(row['min_clearance_m']), 3), jerk=round(float(row['cmd_jerk_p95_vy']), 2), **LOC)
    return o


def main():
    B, out = sys.argv[1], sys.argv[2]
    met = bench_metrics()
    done = {(o['name'], o['seed'], o['method']) for o in map(json.loads, open(out))} if os.path.exists(out) else set()
    with open(out, 'a') as fo:
        for p in sorted(glob.glob(f'{EVAL}/results/{B}/*_crossing_k*_*.csv')):
            lay, seed, cfg = re.match(r'(.+)_crossing_k(\d+)_(\w+)\.csv', os.path.basename(p)).groups()
            rows = [r for r in csv.DictReader(open(p))]
            if not rows or (lay, int(seed), cfg) in done:
                continue
            try:
                o = one(rows[-1], lay, int(seed), cfg, met)
            except Exception as e:                                    # 錄檔壞掉要看得到，不能默默少一筆
                print(f'! {os.path.basename(p)}: {e!r}', file=sys.stderr)
                continue
            fo.write(json.dumps(o, ensure_ascii=False) + '\n')
            fo.flush()


if __name__ == '__main__':
    main()
