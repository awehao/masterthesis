#!/usr/bin/env python3
"""行人位置／速度估計比較（用 Gazebo 實錄 bag 的 /gmpc/obstacles 與行人真值）：舊會車層的位移差法 vs yield_topo 的卡爾曼。trk_eval.py <bag...>"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
os.environ.setdefault('D2_YIELD_SIDE', '1')
import yield_side as YS                                               # noqa: E402
import yield_topo as YT                                               # noqa: E402
CACHE = os.path.expanduser('~/.cache/avoid_bench')


def load(bag):
    f = f'{CACHE}/{os.path.basename(bag)}.npz'
    if not os.path.exists(f):
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
        ty = {t.name: t.type for t in r.get_all_topics_and_types()}
        tp = ['/gmpc/obstacles', '/odometry/filtered'] + [f'/model/dyn_obs_{i}/pose' for i in range(10)]
        r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in tp if t in ty]))
        O, Q, D = [], [], {i: [] for i in range(10)}
        while r.has_next():
            n, d, t = r.read_next()
            m, t = deserialize_message(d, get_message(ty[n])), t * 1e-9
            if n == '/gmpc/obstacles':
                a = np.array(m.data, float).reshape(-1, 5)
                O += [(t, *x) for x in a] or [(t, np.nan, 0, 0, 0, 0)]
            elif n == '/odometry/filtered':
                Q.append((t, m.pose.pose.position.x, m.pose.pose.position.y))
            else:
                D[int(n[15])].append((t, m.pose.position.x, m.pose.position.y))
        os.makedirs(CACHE, exist_ok=True)
        np.savez_compressed(f, O=np.array(O), Q=np.array(Q), **{f'D{i}': np.array(D[i]) for i in D})
    z = np.load(f)
    return {k: z[k] for k in z.files}


def main():
    E = {k: [] for k in ('舊：1 s 位移差＋濾波', '新：卡爾曼')}
    for bag in sys.argv[1:]:
        z = load(bag)
        O, Q = z['O'], z['Q']
        ts = np.unique(O[:, 0])
        old, new = YS.YieldSide(), YT.TopoYield()
        tr = lambda i, t: np.array([np.interp(t, z[f'D{i}'][:, 0], z[f'D{i}'][:, k]) for k in (1, 2)])   # noqa: E731
        for t in ts:
            a = O[(O[:, 0] == t) & np.isfinite(O[:, 1])]
            obs = [dict(x=x[1], y=x[2], radius=x[3], vx=x[4], vy=x[5]) for x in a]
            q = np.array([np.interp(t, Q[:, 0], Q[:, 1]), np.interp(t, Q[:, 0], Q[:, 2])])
            old._smooth(obs, t)
            new._track(t, q, obs)
            for k, L in ((list(E)[0], [(g['P'].mean(0), g['v'], g.get('age', 9)) for g in old._G]), (list(E)[1], [(g.x[:2], g.x[2:], t - g.t0) for g in new.trk if abs(g.seen - t) < 1e-6])):
                for c, v, age in L:
                    if age < 0.8 or np.linalg.norm(c - q) > 4.0:
                        continue
                    d = np.array([np.linalg.norm(tr(i, t) - c) for i in range(10)])
                    i = int(np.argmin(d))
                    if d[i] > 0.7:
                        continue
                    vt = (tr(i, t + 0.3) - tr(i, t - 0.3)) / 0.6
                    s = float(np.linalg.norm(vt))
                    if s < 0.05:
                        continue
                    w = tr(i, t) - c
                    u = vt / s
                    E[k].append((np.linalg.norm(v - vt), abs(math.degrees(math.atan2(u[0] * v[1] - u[1] * v[0], u @ v))), abs(w @ np.array([-u[1], u[0]])), np.linalg.norm(c - q), i, age, s, w @ u, w @ np.array([-u[1], u[0]])))
    for k, e in E.items():
        e = np.array(e)
        cyl = np.isin(e[:, 4], [0, 3, 6, 7, 9])
        for nm, m in (('圓柱', cyl), ('長方箱', ~cyl), ('圓柱、追滿 2 s、3 m 內', cyl & (e[:, 5] > 2) & (e[:, 3] < 3)), ('圓柱、剛出現 <1.5 s', cyl & (e[:, 5] < 1.5))):
            if m.sum() > 20:
                print(f'   {k[:1]} {nm}：{m.sum()} 筆｜速度誤差 p50/p90 {(1e3 * np.percentile(e[m, 0], [50, 90])).round()} mm/s｜方向 p50/p90/p95 {np.percentile(e[m, 1], [50, 90, 95]).round(1)}｜側向位置 p90 {1e3 * np.percentile(e[m, 2], 90):.0f} mm')
        print(f'{k}：{len(e)} 筆｜速度誤差 mm/s p50/p90 {np.percentile(e[:, 0], [50, 90]).round(3) * 1e3}｜方向誤差 度 p50/p90/p95 {np.percentile(e[:, 1], [50, 90, 95]).round(1)}｜側向位置誤差 mm p50/p90 {np.percentile(e[:, 2], [50, 90]).round(3) * 1e3}')


if __name__ == '__main__':
    main()
