#!/usr/bin/env python3
"""行人清單品質（對照台內，追蹤器照跑、會車層不介入）：假行人比例、速度錯、真行人漏抓、第一次確認要多久。ped_quality.py 路線:種子 ... -- 名稱=參數,參數"""
import sys

import numpy as np

import lockstep as L
import yield_topo as YT


def rec(name, sd, fam='n1'):
    F = []

    class Tapper:
        ref_dt, log = 0.05, []

        def apply(self, t, q, v, X, obs, dt, **k):
            F.append((t, np.array(q[:2]), [dict(o) for o in obs]))
            return None
    m0 = L.make_layer
    L.make_layer = lambda *a: (m0('old', a[1], a[2]), Tapper())[1]
    o, H, S, tap = L.run(fam, name, sd, 'old', trace=True)
    L.make_layer = m0
    return F, S, H


def score(F, S, kv):
    for k, v in kv.items():
        setattr(YT, k, v)
    pd = YT.Peds()
    n = ph = bad = near = hit = 0
    er = []
    for t, q, obs in F:
        pd.step(t, q, obs)
        C = [(f(t), max(a, b) if k == 'box' else a) for k, a, b, f in S['mov']]
        seen = set()
        for g in pd.G:
            d = [np.hypot(*(c - g.x[:2])) - r for (c, _), r in C]
            i = int(np.argmin(d))
            n += 1
            if d[i] > 0.6:
                ph += 1
                continue
            seen.add(i)
            e = np.hypot(*(g.x[2:] - C[i][0][1]))
            bad += e > 0.12
            er.append(e)
        A = np.array([[o['x'], o['y']] for o in obs if not o.get('static')]).reshape(-1, 2)
        for i, ((c, v), r) in enumerate(C):
            if np.hypot(*v) > 0.08 and np.hypot(*(c - q)) < 3.5 and len(A) and np.min(np.hypot(*(A - c).T)) < r + 0.15:
                near += 1
                hit += i in seen
    return n, ph, bad, near, hit, er


if __name__ == '__main__':
    R = [rec(*(a.split(':')[0], int(a.split(':')[1]))) for a in sys.argv[1:]]
    D = dict(ANC_MIN=0.0, NET_V=0.08, NET_CONS=0.6)
    for nm, kv in {'原（無淨位移、無記憶）': dict(NET_V=0.0, NET_CONS=-9.0), '淨位移': {}, '＋靜物記憶 1.0 s': dict(ANC_MIN=1.0), '＋靜物記憶 0.5 s': dict(ANC_MIN=0.5), '＋靜物記憶 2.0 s': dict(ANC_MIN=2.0)}.items():
        T = [score(F, S, {**D, **kv}) for F, S, _ in R]
        n, ph, bad, near, hit = (sum(t[i] for t in T) for i in range(5))
        er = np.concatenate([t[5] for t in T])
        print(f'{nm:<20} 清單 {n:5d}｜假行人 {100 * ph / n:4.1f}%｜速度錯>0.12 {100 * bad / n:4.1f}%｜速度誤差 p90 {1e3 * np.percentile(er, 90):.0f} mm/s｜真行人有進清單 {100 * hit / near:4.1f}%', flush=True)
