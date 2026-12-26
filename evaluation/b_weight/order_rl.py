#!/usr/bin/env python3
"""強化學習新設計的第一版（12/26）：看現場決定「先做哪一件、從哪一側、邊走邊夾還是停下來伸手」。環境＝order_sim.py。
學什麼：每個做法一個分數＝預估「選了它，整趟還要多久」。先有一個算得出來的底（路長＋動作時間，不看人），網路只學人造成的差別（殘差）。
怎麼學：近似策略迭代——在走到的狀態上，把每個能選的做法都往前推演到整趟結束（同一批行人），拿實際的整趟時間當答案訓練網路；換成新策略再推演，重複幾輪。
輸入（每個做法）：走多久、動作多久、之後還要多久、比最短的多多少、哪一種做法、現在有沒有人擋、那人站多久了、離多近、是不是正走過來、現在看不看得到、上次看到時有沒有人擋、還剩幾件、等多久了、看到幾個人。
用法（.venv-dl0）：order_rl.py train <輸出資料夾> <工作數（可多個，如 2,4）> <工作程序> <每輪秒數> <輪數>  ／ test <策略.npz> <起始編號> <格局數> <工作數>"""
import json
import math
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import order_sim as Q                                                # noqa: E402
SC, NF = 20.0, 19


class Mem:
    """記得每個做法上次看到時有沒有人擋、多久前看到的。"""

    def __init__(self, n):
        self.t = np.full(n, -99.0); self.b = np.zeros(n)

    def see(self, M, o, vis):
        self.t[vis] = M.t; self.b[vis] = o.blk[vis]


def feats(M, o, mem, cur):
    W = M.W; n = len(W.O); k = np.where(o.ok)[0]
    if not hasattr(W, 'mode1'):
        W.mode1 = np.array([[x['mode'] == 'move', x['mode'] == 'stop', x['mode'] == 'drawer'] for x in W.O], float); W.mid = np.array([(x['seg'][0] + x['seg'][1]) / 2 for x in W.O])
    vis = Q.visible(W.P[M.p], W.mid); mem.see(M, o, vis); ns = 0
    if M.m:
        ns = int(Q.visible(W.P[M.p], M.X[:, M.tk()]).sum())
    F = np.zeros((len(k), NF)); e = o.est[k]; F[:, 0] = o.go[k] / 60; F[:, 1] = W.dur[k] / 50; F[:, 2] = o.after[k] / 150; F[:, 3] = np.minimum(e - e.min(), 60.0) / 30; F[:, 4:7] = W.mode1[k]; F[:, 7] = o.blk[k]; F[:, 8] = np.log1p(o.held[k]) / 5; F[:, 9] = o.near[k] / 6; F[:, 10] = o.appr[k] * 2
    F[:, 11] = (k == cur) if cur is not None else 0.0; F[:, 12] = vis[k]; F[:, 13] = np.minimum(M.t - mem.t[k], 99.0) / 60; F[:, 14] = mem.b[k]; F[:, 15] = bin(o.left).count('1') / 4; F[:, 16] = min(M.wait, 60.0) / 30; F[:, 17] = ns / 3; F[:, 18] = (o.near[k] < 1.5)
    return k, F


class Net:
    """numpy 前向（推演用）。輸入＝該做法的特徵＋全部做法的平均與最小。"""

    def __init__(self, w=None):
        self.w = w

    def __call__(self, F):
        if self.w is None:
            return np.zeros(len(F))
        x = np.concatenate([F, np.broadcast_to(F.mean(0), F.shape), np.broadcast_to(F.min(0), F.shape)], 1).astype(np.float32); L = len(self.w) // 2
        for i in range(L):
            x = x @ self.w[2 * i] + self.w[2 * i + 1]
            if i < L - 1:
                x = np.maximum(x, 0.0)
        return SC * x[:, 0].astype(float)


class Policy:
    def __init__(self, net, base_x=None, stick=1.0):
        self.net, self.X, self.stick, self.mem = net, base_x, stick, None

    def start(self, M):
        self.mem = Mem(len(M.W.O))

    def __call__(self, M, o, cur):
        k, F = feats(M, o, self.mem, cur); c = o.est[k].copy()
        c += self.net(F) if self.X is None else np.where(o.blk[k], np.maximum(self.X - o.go[k], 0.0), 0.0)
        if cur is not None:
            c[k == cur] -= self.stick
        self.k, self.F = k, F; return int(k[np.argmin(c)])


def run(M, pol, cur=None, force=None, t_max=600.0, rec=None, eps=0.0, rng=None):
    """從目前狀態跑到整趟結束。force＝(做法, 秒數)：先照它走幾秒。rec＝記錄 (狀態, 特徵) 供抽樣。"""
    tf = M.t + (force[1] if force else 0.0)
    while not M.done.all() and M.t < t_max:
        o = Q.Obs(M); a = pol(M, o, cur)
        if force and M.t < tf and o.ok[force[0]]:
            a = force[0]
        elif eps and rng.random() < eps:
            a = int(rng.choice(pol.k))
        if rec is not None:
            rec.append((M.t, M.p, M.done.copy(), M.wait, cur, pol.mem.t.copy(), pol.mem.b.copy(), pol.k, pol.F, o.est[pol.k], bool(o.blk.any() or (o.near < 1.5).any())))
        cur = a; M.go(a)
    return M.finish() if M.done.all() else t_max


def worker(a):
    """收一批資料：回 (特徵, 群組大小, 目標殘差)。"""
    wid, w, X, jobs, sec, sd = a; os.environ['OMP_NUM_THREADS'] = '1'; Q.D.TMP = '%s/w%d' % (os.environ.get('DIV_TMP', '/tmp/div_scenes'), wid); rng = np.random.default_rng(sd); pol = Policy(Net(w), X); t0 = time.time(); FF, NN, YY = [], [], []; pool = {}; ne = 0
    while time.time() - t0 < sec:
        nj = int(rng.choice(jobs)); i = 5000 + int(rng.integers(400)); W = pool.get((i, nj))
        if W is None:
            W = pool[i, nj] = Q.World(i, nj)
        if not W.ok:
            continue
        ms = int(rng.integers(1 << 30)); M = Q.Mission(W, ms, int(rng.integers(1, 5))); M.reset(); np.random.seed(0); pol.start(M); rec = []; run(M, pol, rec=rec, eps=0.03, rng=rng); ne += 1
        z = [r for r in rec if r[-1] and len(r[7]) > 1] or [r for r in rec if len(r[7]) > 1]
        if not z:
            continue
        for r in [z[j] for j in rng.choice(len(z), min(4, len(z)), replace=False)]:
            k, F, e = r[7], r[8], r[9]; y = np.zeros(len(k))
            for q in range(len(k)):
                M.t, M.p, M.done, M.wait = r[0], r[1], r[2].copy(), r[3]; pol.mem.t, pol.mem.b = r[5].copy(), r[6].copy(); np.random.seed(1); y[q] = run(M, pol, cur=r[4], force=(int(k[q]), 4.0)) - r[0]
            FF.append(F); NN.append(len(k)); YY.append(np.clip(y - e, -10, 120) / SC)
    return np.concatenate(FF).astype(np.float32), np.array(NN), np.concatenate(YY).astype(np.float32), ne


def fit(F, N, Y, w0, seed=0, ep=12, hid=96):
    import torch
    torch.manual_seed(seed); torch.set_num_threads(4); g = np.repeat(np.arange(len(N)), N); s = np.r_[0, np.cumsum(N)]; mean = (np.add.reduceat(F, s[:-1], 0) / N[:, None]).astype(np.float32); mn = np.minimum.reduceat(F, s[:-1], 0)
    X = torch.tensor(np.concatenate([F, mean[g], mn[g]], 1)); Yt = torch.tensor(Y); net = torch.nn.Sequential(torch.nn.Linear(3 * NF, hid), torch.nn.ReLU(), torch.nn.Linear(hid, hid), torch.nn.ReLU(), torch.nn.Linear(hid, 1)); P = [p for p in net.parameters()]
    if w0 is not None:
        with torch.no_grad():
            for i, p in enumerate(P):
                p.copy_(torch.tensor(w0[i].T if i % 2 == 0 else w0[i]))
    te = np.random.default_rng(seed).random(len(N)) < 0.1; tr = torch.tensor(~te[g]); va = torch.tensor(te[g]); gt = torch.tensor(g); op = torch.optim.Adam(net.parameters(), 1e-3, weight_decay=1e-5); I = torch.where(tr)[0]; n = len(N); Ym = torch.zeros(n).index_add_(0, gt, Yt) / torch.tensor(N, dtype=torch.float32); best = (9e9, None); T0 = len(I) // 2048 + 1
    sch = torch.optim.lr_scheduler.CosineAnnealingLR(op, ep * T0)

    def loss(ix):
        p = net(X[ix])[:, 0]; return torch.nn.functional.smooth_l1_loss(p, Yt[ix], beta=0.5)
    for e in range(ep):
        for b in I[torch.randperm(len(I))].split(2048):
            l = loss(b); op.zero_grad(); l.backward(); op.step(); sch.step()
        with torch.no_grad():
            v = float(loss(va))
        if v < best[0]:
            best = (v, [p.detach().numpy().T.copy() if i % 2 == 0 else p.detach().numpy().copy() for i, p in enumerate(P)])
    return best[1], best[0], float(((Yt - Ym[gt])[va] ** 2).mean() ** 0.5) * SC


def bench(w, C, X=25.0):
    """同一批題目：一直等／規則／強化學習／完美知道未來。"""
    R = []
    for W, sd, m in C:
        M = Q.Mission(W, sd, m); f = Q.best_static(W); r = [Q.tour(W, f), Q.run_fixed(M, f)]
        for p in (Policy(None, X), Policy(Net(w))):
            M.reset(); np.random.seed(0); p.start(M); r.append(run(M, p))
        R.append(r + [min(Q.run_fixed(M, s) for s in Q.seqs(W))])
    return np.array(R)


def show(A):
    b = A[:, 1] - A[:, -1] > 5; d = A[:, 2] - A[:, 3]; g = np.random.default_rng(0); bs = [d[g.integers(len(d), size=len(d))].mean() for _ in range(2000)]; o = '%d 趟，其中 %d 趟有人擋到\n' % (len(A), b.sum())
    for h, x in zip(('沒有人', '一直等', '規則', '強化學習', '完美知道未來'), A.T):
        o += '  %-8s 平均 %.1f 秒 ｜有人擋到的 %.1f 秒\n' % (h, x.mean(), x[b].mean())
    return o + '  強化學習比規則快 %.2f 秒（95%% 範圍 %.2f～%.2f）；有人擋到的趟次快 %.1f 秒；快／慢超過 1 秒 %d／%d 趟' % (d.mean(), *np.percentile(bs, [2.5, 97.5]), d[b].mean(), (d > 1).sum(), (d < -1).sum())


if __name__ == '__main__':
    if sys.argv[1] == 'train':
        out, jobs, nw, sec, it = sys.argv[2], [int(x) for x in sys.argv[3].split(',')], int(sys.argv[4]), float(sys.argv[5]), int(sys.argv[6]); os.makedirs(out, exist_ok=True); w, D_ = None, []; C = {n: Q.cases(2000, 40, n, 4) for n in jobs}
        with mp.get_context('fork').Pool(nw) as pool:
            for r in range(it):
                t = time.time(); Z = pool.map(worker, [(q, w, 25.0 if w is None else None, jobs, sec, 1000 * r + q) for q in range(nw)]); D_.append((np.concatenate([z[0] for z in Z]), np.concatenate([z[1] for z in Z]), np.concatenate([z[2] for z in Z]))); D_ = D_[-2:]
                w, v, sp = fit(np.concatenate([d[0] for d in D_]), np.concatenate([d[1] for d in D_]), np.concatenate([d[2] for d in D_]), w, seed=r); np.savez(out + '/policy_%d.npz' % r, *w)
                print('第 %d 輪：%d 個狀態（%d 趟），驗證誤差 %.4f，%.0f 秒' % (r, len(D_[-1][1]), sum(z[3] for z in Z), v, time.time() - t), flush=True)
                for n in jobs:
                    print('  工作 %d 件：%s' % (n, show(bench(w, C[n])).split('\n')[-1].strip()), flush=True)
        np.savez(out + '/policy.npz', *w)
    else:
        z = np.load(sys.argv[2]); w = [z[k] for k in z.files]; print(show(bench(w, Q.cases(int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), 4))))
