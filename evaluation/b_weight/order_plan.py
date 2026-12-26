#!/usr/bin/env python3
"""分工決策的「不知道未來」上限（12/26）：強化學習最多能學到多好。
做法：每次要決定時，依「現在看得到的」抽 NF 個可能的未來（站著的人還會站多久、走動的人要去哪、看不到的人可能在哪，分布和模擬器完全一樣），
  每個選項在每個未來裡都用簡單規則往前推演到整趟結束，挑平均最短的。這等於「把機率都算對的規劃」，任何學出來的策略在這個模擬裡都很難比它好太多。
只跑「規則比完美知道未來慢超過 GAP 秒」的趟次；其他趟次本來就最多只能再省 GAP 秒。
用法（系統 python 即可）：order_plan.py <起始編號> <格局數> <工作數> <工作程序> <輸出.jsonl>"""
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import order_rl as RL                                                # noqa: E402
import order_sim as Q                                                # noqa: E402
NF, GAP, STAY, X = int(os.environ.get('PLAN_NF', '24')), float(os.environ.get('PLAN_GAP', '3')), (8.0, 90.0), 25.0


def future(M, g):
    """抽一個可能的未來：回 (X, H)，現在以前的照實際，現在以後的照抽到的。"""
    W, a = M.W, M.tk(); n = M.X.shape[1]; X_, H_ = M.X.copy(), M.H.copy(); p0 = W.P[M.p]; see = Q.visible(p0, M.X[:, a]) if M.m else []
    for j in range(M.m):
        h = float(M.H[j, a]); tg = None; rest = 0.0
        if see[j]:
            p = M.X[j, a].copy()
            if h > 0 or a == 0 or np.hypot(*(M.X[j, a] - M.X[j, a - 1])) < 1e-6:
                rest = float(np.exp(g.uniform(np.log(max(h, STAY[0])), np.log(max(STAY[1], h + 0.5))))) - h
            else:                                                     # 走動中：方向看得到，去哪裡依方向猜
                v = M.X[j, a] - M.X[j, a - 1]; d = W.spots - p; c = (d @ v) / np.maximum(np.hypot(*d.T) * np.hypot(*v), 1e-9); k = np.where((c > 0.996) & (np.hypot(*d.T) > 0.2))[0]; tg = W.spots[int(g.choice(k))] if len(k) else W.spots[g.integers(len(W.spots))]
        else:                                                         # 看不到：可能在任何看不到的地方
            for _ in range(30):
                p = W.spots[g.integers(len(W.spots))].copy()
                if not Q.visible(p0, p[None])[0]:
                    break
            rest = float(np.exp(g.uniform(*np.log(STAY)))) * float(g.uniform(0, 1)); h = 0.0
        t = a + 1; held = h
        while t < n:
            if tg is None:
                m = min(max(int(np.ceil(rest / 0.5)), 1), n - t); X_[j, t:t + m] = p; H_[j, t:t + m] = held + 0.5 * np.arange(1, m + 1); t += m; tg = W.spots[g.integers(len(W.spots))]
            else:
                d = tg - p; L = float(np.hypot(*d)); m = min(max(int(np.ceil(L / 0.25)), 1), n - t); f = np.minimum(np.arange(1, m + 1) * 0.25 / max(L, 1e-9), 1.0)[:, None]; X_[j, t:t + m] = p + f * d; H_[j, t:t + m] = 0.0; t += m; p = tg.copy(); tg = None; held = 0.0
                rest = float(np.exp(g.uniform(*np.log(STAY))))
    return X_, H_


def with_future(M, XH):
    """同一個任務狀態、換一個未來。"""
    N = Q.Mission.__new__(Q.Mission); N.W, N.m, N.X, N.H = M.W, M.m, XH[0], XH[1]; N.blk = np.zeros_like(M.blk)
    for k, o in enumerate(M.W.O):
        for j in range(M.m):
            N.blk[k] |= Q.seg_dist(N.X[j], *o['seg']) < Q.R_BLK
    N.t, N.p, N.done, N.tr, N.wait, N.fail = M.t, M.p, M.done.copy(), M.tr, M.wait, False; return N


def tour_plan(M, seed):
    """用規劃跑完一趟。回整趟秒數、決定次數。"""
    W = M.W; g = np.random.default_rng(seed); M.reset(); np.random.seed(0); base = RL.Policy(None, X); base.start(M); cur = None; last = None; t_last = -99.0; nd = 0
    while not M.done.all() and M.t < 600:
        o = Q.Obs(M); key = (M.done.tobytes(), o.blk.tobytes())
        ks = np.where(o.ok)[0]; ks = ks[o.est[ks] <= o.est[ks].min() + 45.0]
        if len(ks) > 1 and (key != last or M.t - t_last >= 6.0) and M.m:
            F = [with_future(M, future(M, g)) for _ in range(NF)]; C = np.zeros((len(ks), NF))
            for i, N in enumerate(F):
                s = (N.t, N.p, N.done.copy(), N.wait)
                for q, k in enumerate(ks):
                    N.t, N.p, N.done, N.wait = s[0], s[1], s[2].copy(), s[3]; np.random.seed(1); base.mem = RL.Mem(len(W.O)); C[q, i] = RL.run(N, base, cur=cur, force=(int(k), 6.0))
            m = C.mean(1); b = int(np.argmin(m))
            if cur is not None and cur in ks:                         # 沒有明顯比較好就不改主意
                ic = int(np.where(ks == cur)[0][0]); d = C[ic] - C[b]
                if d.mean() < max(0.5, 1.0 * d.std() / np.sqrt(NF)):
                    b = ic
            cur = int(ks[b]); last, t_last = key, M.t; nd += 1
        elif cur is None or not o.ok[cur]:
            cur = int(ks[np.argmin(o.est[ks])])
        M.go(cur)
    return (M.finish() if M.done.all() else 600.0), nd


def one(a):
    i, nj, sd, m, w = a; Q.D.TMP = '%s/p%d' % (os.environ.get('DIV_TMP', '/tmp/div_scenes'), i % 1000 + 1000 * nj); t0 = time.time(); W = Q.World(i, nj); out = []
    if not W.ok:
        return out
    S_ = Q.seqs(W); f = min(S_, key=lambda s: Q.tour(W, s))
    for q in range(len(sd)):
        M = Q.Mission(W, sd[q], m[q]); r = dict(i=i, nj=nj, m=m[q], free=Q.tour(W, f), wait=Q.run_fixed(M, f), best=min(Q.run_fixed(M, s) for s in S_)); p = RL.Policy(None, X); M.reset(); np.random.seed(0); p.start(M); r['rule'] = RL.run(M, p)
        if w is not None:
            p = RL.Policy(RL.Net(w)); M.reset(); np.random.seed(0); p.start(M); r['rl'] = RL.run(M, p)
        if r['rule'] - r['best'] > GAP:
            r['plan'], r['nd'] = tour_plan(M, 7 + sd[q])
        r['wall'] = round(time.time() - t0, 1); out.append({k: round(float(v), 2) for k, v in r.items()})
    return out


if __name__ == '__main__':
    n0, nl, nj, nw, f = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), sys.argv[5]; g = np.random.default_rng(n0); w = None
    if len(sys.argv) > 6:
        z = np.load(sys.argv[6]); w = [z[k] for k in z.files]
    J = [(i, nj, [100000 * q + i for q in range(4)], [int(x) for x in g.integers(1, 4, 4)], w) for i in range(n0, n0 + nl)]
    with mp.get_context('fork').Pool(nw) as pool, open(f, 'a') as h:
        for r in pool.imap_unordered(one, J):
            for x in r:
                h.write(json.dumps(x) + '\n')
            h.flush()
    print('done')
