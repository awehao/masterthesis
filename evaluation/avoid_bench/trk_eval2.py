#!/usr/bin/env python3
"""行人清單品質（Gazebo 實錄）：會車層拿去規劃的行人裡，多少是假的、多少速度錯；真行人有沒有漏。trk_eval2.py bag..."""
import sys

import numpy as np

import trk_eval as E
import yield_topo as YT
KIND = [('cyl', .25), ('box', .35), ('box', .6), ('cyl', .15), ('box', .4), ('box', .8), ('cyl', .25), ('cyl', .3), ('box', .5), ('cyl', .2)]


def main(cfgs):
    Z = [E.load(b) for b in sys.argv[1:]]
    for nm, kv in cfgs.items():
        for k, v in dict(KF_TURN=0.03, NET_V=0.06, NET_CONS=0.45, KF_Q=0.02, KF_R=0.10, KF_MIN_AGE=0.8).items():
            setattr(YT, k, kv.get(k, v))
        n = ph = bad = near = hit = 0
        dirs = []
        for z in Z:
            O, Q, L = z['O'], z['Q'], YT.Peds()
            ts, i0 = np.unique(O[:, 0], return_index=True)
            pos = np.array([[np.interp(ts, z[f'D{i}'][:, 0], z[f'D{i}'][:, k]) for k in (1, 2)] for i in range(10)])   # (10,2,T)
            vel = np.array([[(np.interp(ts + 0.3, z[f'D{i}'][:, 0], z[f'D{i}'][:, k]) - np.interp(ts - 0.3, z[f'D{i}'][:, 0], z[f'D{i}'][:, k])) / 0.6 for k in (1, 2)] for i in range(10)])
            qs = np.c_[np.interp(ts, Q[:, 0], Q[:, 1]), np.interp(ts, Q[:, 0], Q[:, 2])]
            for j, (t, a) in enumerate(zip(ts, np.split(O[:, 1:], i0[1:]))):
                a = a[np.isfinite(a[:, 0])]
                L.step(t, qs[j], [dict(x=x[0], y=x[1], radius=x[2], vx=x[3], vy=x[4]) for x in a])
                seen = set()
                for k in L.G:
                    d = np.linalg.norm(pos[:, :, j] - k.x[:2], axis=1) - np.array([c[1] for c in KIND])
                    i = int(np.argmin(d))
                    n += 1
                    if d[i] > 0.6:
                        ph += 1
                        continue
                    seen.add(i)
                    e = np.linalg.norm(k.x[2:] - vel[i, :, j])
                    bad += e > 0.12
                    dirs.append(e)
                for i in range(10):                                   # 追蹤器有給點、3.5 m 內、真的在動的行人有沒有進清單
                    if np.linalg.norm(vel[i, :, j]) > 0.08 and np.linalg.norm(pos[i, :, j] - qs[j]) < 3.5 and len(a) and np.min(np.linalg.norm(a[:, :2] - pos[i, :, j], axis=1)) < KIND[i][1] + 0.15:
                        near += 1
                        hit += i in seen
        print(f'{nm:<22} 清單 {n:5d}｜假行人 {100 * ph / n:4.1f}%｜速度錯>0.12 {100 * bad / n:4.1f}%｜速度誤差 p50/p90 {1e3 * np.percentile(dirs, 50):.0f}/{1e3 * np.percentile(dirs, 90):.0f} mm/s｜真行人有進清單 {100 * hit / near:4.1f}%', flush=True)


if __name__ == '__main__':
    main({'都關（前一版）': dict(KF_TURN=0.0, NET_V=0.0, NET_CONS=-9.0), '＋折返偵測': dict(NET_V=0.0, NET_CONS=-9.0), '＋折返＋淨位移': {}, '淨位移較嚴 0.6': dict(NET_CONS=0.6, NET_V=0.08), 'Q 0.04': dict(KF_Q=0.04), 'R 0.07': dict(KF_R=0.07), '折返 0.08': dict(KF_TURN=0.08)})
