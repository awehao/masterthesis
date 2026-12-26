#!/usr/bin/env python3
"""分工決策的強化學習第二版（12/26 晚）：只學「這個做法比簡單規則挑的好幾秒」，沒把握就照規則。環境＝order_sim.py。
為什麼改：第一版（order_rl.py）學「整趟還要多久」，答案裡大部分是各做法共同的變動（之後遇到誰），真正要比的差別被蓋掉 ⇒ 沒贏過規則，沒人擋的趟次還會亂換。
怎麼學：在走到的狀態上，把每個做法照同一個未來往前推到整趟結束（之後照目前的策略），答案＝跟規則那個做法的秒數差 ⇒ 共同的變動抵銷。換成新策略再推，重複幾輪。
怎麼用：預測能省超過 MARGIN 秒才不照規則；已經改走別的就走下去，除非預測變成比規則慢。
用法（.venv-dl0）：order_adv.py train <輸出資料夾> <工作數，如 2,4> <工作程序> <每輪秒數> <輪數>  ／ test <策略.npz> <起始編號> <格局數> <工作數> <工作程序> [輸出.jsonl]"""
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import order_rl as V1                                                # noqa: E402
import order_sim as Q                                                # noqa: E402
SC, X, STICK, MARGIN = 20.0, 25.0, 1.0, float(os.environ.get('ADV_MARGIN', '1.5')); NF = V1.NF + 4


def feats(M, o, mem, cur, c, r):
    """第一版的特徵＋規則分數差、是不是規則挑的、其他剩下的工作有幾件全被擋住、這件工作還有沒有沒被擋的做法。"""
    k, F = V1.feats(M, o, mem, cur); W = M.W; left = [j for j in range(len(W.jobs)) if not M.done[j]]
    free = {j: bool((~o.blk[(W.oj == j)]).any()) for j in left}; other = np.array([sum(not free[j] for j in left if j != W.oj[q]) for q in k], float)
    G = np.zeros((len(k), 4)); G[:, 0] = np.minimum(c - c.min(), 60.0) / 30; G[:, 1] = (k == r); G[:, 2] = other / 2; G[:, 3] = [free[W.oj[q]] for q in k]; return k, np.concatenate([F, G], 1)


class Net:
    def __init__(self, w=None):
        self.w = w

    def __call__(self, F):
        x = np.concatenate([F, np.broadcast_to(F.mean(0), F.shape), np.broadcast_to(F.min(0), F.shape)], 1).astype(np.float32); L = len(self.w) // 2
        for i in range(L):
            x = x @ self.w[2 * i] + self.w[2 * i + 1]
            if i < L - 1:
                x = np.maximum(x, 0.0)
        return SC * x[:, 0].astype(float)


class Policy:
    """net=None ⇒ 就是簡單規則。"""

    def __init__(self, net=None, margin=MARGIN):
        self.net, self.mg, self.mem = net, margin, None

    def start(self, M):
        self.mem = V1.Mem(len(M.W.O)); self.dev = False

    def __call__(self, M, o, cur):
        ks = np.where(o.ok)[0]; c = o.est[ks] + np.where(o.blk[ks], np.maximum(X - o.go[ks], 0.0), 0.0); c0 = c.copy()
        if cur is not None and not self.dev:
            c0[ks == cur] -= STICK
        r = int(ks[np.argmin(c0)]); self.k, self.F = feats(M, o, self.mem, cur, c, r); self.r = r
        if self.net is None or len(ks) < 2:
            return r
        d = self.net(self.F); d = d - d[ks == r][0]; b = int(np.argmin(d)); near = bool(o.blk.any() or (o.near < 1.5).any())
        if self.dev and cur in ks and cur != r and d[ks == cur][0] < 0.0 and d[b] > d[ks == cur][0] - self.mg:
            return int(cur)                                           # 已經改走別的，還是比規則好 ⇒ 走下去
        self.dev = bool(near and d[b] < -self.mg); return int(ks[b]) if self.dev else r


def run(M, pol, cur=None, force=None, t_max=600.0, rec=None, eps=0.0, rng=None):
    tf = M.t + (force[1] if force else 0.0)
    while not M.done.all() and M.t < t_max:
        o = Q.Obs(M); dev0 = pol.dev; a = pol(M, o, cur)
        if force and M.t < tf and o.ok[force[0]]:
            a = force[0]; pol.dev = a != pol.r
        elif eps and rng.random() < eps:
            a = int(rng.choice(pol.k)); pol.dev = a != pol.r
        if rec is not None:
            rec.append((M.t, M.p, M.done.copy(), M.wait, cur, pol.mem.t.copy(), pol.mem.b.copy(), pol.k, pol.F, o.est[pol.k], bool(o.blk.any() or (o.near < 1.5).any()), pol.r, dev0))
        cur = a; M.go(a)
    return M.finish() if M.done.all() else t_max


def worker(a):
    """收一批資料：回 (特徵, 每個狀態幾個做法, 跟規則那個做法的秒數差, 哪個是規則的)。"""
    wid, w, jobs, sec, sd = a; os.environ['OMP_NUM_THREADS'] = '1'; Q.D.TMP = '%s/w%d' % (os.environ.get('DIV_TMP', '/tmp/div_scenes'), wid); rng = np.random.default_rng(sd); pol = Policy(None if w is None else Net(w)); t0 = time.time(); FF, NN, YY, RR = [], [], [], []; pool = {}; ne = 0; t0 = time.process_time()
    while time.process_time() - t0 < sec:   # 用計算時間，被暫停不算
        nj = int(rng.choice(jobs)); i = 5000 + int(rng.integers(400)); W = pool.get((i, nj))
        if W is None:
            W = pool[i, nj] = Q.World(i, nj)
        if not W.ok:
            continue
        M = Q.Mission(W, int(rng.integers(1 << 30)), int(rng.integers(1, 5))); M.reset(); np.random.seed(0); pol.start(M); rec = []; run(M, pol, rec=rec, eps=0.02, rng=rng); ne += 1
        z = [r for r in rec if r[-3] and len(r[7]) > 1]
        if not z:
            continue
        for r in [z[j] for j in rng.choice(len(z), min(5, len(z)), replace=False)]:
            k, F, e = r[7], r[8], r[9]; use = (e <= e.min() + 45.0) | (k == r[11]); y = np.zeros(len(k))
            for q in np.where(use)[0]:
                M.t, M.p, M.done, M.wait = r[0], r[1], r[2].copy(), r[3]; pol.mem.t, pol.mem.b, pol.dev = r[5].copy(), r[6].copy(), r[12]; np.random.seed(1); y[q] = run(M, pol, cur=r[4], force=(int(k[q]), 6.0))
            FF.append(F[use]); NN.append(int(use.sum())); YY.append(np.clip(y[use] - y[k == r[11]][0], -90, 90) / SC); RR.append((k == r[11])[use])
    return np.concatenate(FF).astype(np.float32), np.array(NN), np.concatenate(YY).astype(np.float32), np.concatenate(RR), ne


def fit(D, w0, seed=0, ep=20, hid=96):
    """最小平方（要學的是平均差多少，不是中位數）；只看跟規則那個做法的差。"""
    import torch
    F, N, Y, R = (np.concatenate([d[q] for d in D]) for q in range(4)); torch.manual_seed(seed); torch.set_num_threads(4); s = np.r_[0, np.cumsum(N)]; g = np.repeat(np.arange(len(N)), N); mean = (np.add.reduceat(F, s[:-1], 0) / N[:, None]).astype(np.float32); mn = np.minimum.reduceat(F, s[:-1], 0)
    ir = np.where(R)[0]; assert len(ir) == len(N); Xt = torch.tensor(np.concatenate([F, mean[g], mn[g]], 1)); Yt = torch.tensor(Y); ref = torch.tensor(ir[g]); net = torch.nn.Sequential(torch.nn.Linear(3 * NF, hid), torch.nn.ReLU(), torch.nn.Linear(hid, hid), torch.nn.ReLU(), torch.nn.Linear(hid, 1)); P = list(net.parameters())
    if w0 is not None:
        with torch.no_grad():
            for i, p in enumerate(P):
                p.copy_(torch.tensor(w0[i].T if i % 2 == 0 else w0[i]))
    te = np.random.default_rng(seed).random(len(N)) < 0.12; nr = ~R; tr = torch.tensor(np.where(~te[g] & nr)[0]); va = torch.tensor(np.where(te[g] & nr)[0]); bs = 2048; T0 = max(len(tr) // bs, 1); op = torch.optim.AdamW(P, 1.5e-3, weight_decay=1e-3); sch = torch.optim.lr_scheduler.CosineAnnealingLR(op, ep * T0 + 1); best = (9e9, None)

    def loss(ix):
        return ((net(Xt[ix])[:, 0] - net(Xt[ref[ix]])[:, 0] - Yt[ix]) ** 2).mean()
    for e in range(ep):
        for b in tr[torch.randperm(len(tr))].split(bs):
            l = loss(b); op.zero_grad(); l.backward(); op.step(); sch.step()
        with torch.no_grad():
            v = float(loss(va))
        if v < best[0]:
            best = (v, [p.detach().numpy().T.copy() if i % 2 == 0 else p.detach().numpy().copy() for i, p in enumerate(P)])
    return best[1], best[0] ** 0.5 * SC, float((Yt[va] ** 2).mean() ** 0.5) * SC


def one(a):
    """一種格局的幾趟：一直等／規則／強化學習／完美知道未來。"""
    i, nj, sd, ms, w, mg = a; Q.D.TMP = '%s/t%d' % (os.environ.get('DIV_TMP', '/tmp/div_scenes'), os.getpid()); W = Q.World(i, nj); out = []
    if not W.ok:
        return out
    S_ = Q.seqs(W); f = min(S_, key=lambda s: Q.tour(W, s))
    for q in range(len(sd)):
        M = Q.Mission(W, sd[q], ms[q]); r = dict(i=i, nj=nj, sd=sd[q], m=ms[q], wait=Q.run_fixed(M, f), best=min(Q.run_fixed(M, s) for s in S_))
        for h, p in (('rule', Policy()), *(('rl%g' % g, Policy(Net(w), g)) for g in mg)):
            M.reset(); np.random.seed(0); p.start(M); r[h] = run(M, p)
        out.append(r)
    return out


def cases(n0, nl, nj, per, w, mg):
    g = np.random.default_rng(n0); return [(i, nj, [100000 * q + i for q in range(per)], [int(x) for x in g.integers(1, 4, per)], w, mg) for i in range(n0, n0 + nl)]


def show(R, h='rl1.5'):
    A = {k: np.array([r[k] for r in R]) for k in ('wait', 'best', 'rule', h)}; d = A['rule'] - A[h]; b = A['wait'] - A['best'] > 5; g = np.random.default_rng(0); ci = lambda x: np.percentile([x[g.integers(len(x), size=len(x))].mean() for _ in range(2000)], [2.5, 97.5])   # noqa: E731
    return '%d 趟：規則 %.1f、強化學習 %.1f 秒，快 %.2f（95%% %.2f～%.2f）；有人擋到的 %d 趟快 %.1f（%.1f～%.1f）；快／慢超過 1 秒 %d／%d 趟' % (len(d), A['rule'].mean(), A[h].mean(), d.mean(), *ci(d), b.sum(), d[b].mean() if b.any() else 0, *(ci(d[b]) if b.any() else (0, 0)), (d > 1).sum(), (d < -1).sum())


if __name__ == '__main__':
    if sys.argv[1] == 'train':
        out, jobs, nw, sec, it = sys.argv[2], [int(x) for x in sys.argv[3].split(',')], int(sys.argv[4]), float(sys.argv[5]), int(sys.argv[6]); os.makedirs(out, exist_ok=True); w, D_ = None, []
        for r in range(it):
            t = time.time()
            with mp.get_context('fork').Pool(nw) as pool:
                Z = pool.map(worker, [(q, w, jobs, sec, 77000 + 1000 * r + q) for q in range(nw)])
            D_ += [z[:4] for z in Z]; w, v, sp = fit(D_, w, seed=r); np.savez(out + '/policy_%d.npz' % r, *w); s = '第 %d 輪：累計 %d 個狀態，預測誤差 %.1f 秒（什麼都不學 %.1f），%.0f 秒' % (r, sum(len(d[1]) for d in D_), v, sp, time.time() - t); print(s, flush=True)
            with mp.get_context('fork').Pool(nw) as pool:
                for n in jobs:
                    R = [x for y in pool.imap_unordered(one, cases(2000, 80, n, 4, w, (0.5, 1.5, 3.0))) for x in y]
                    for m in ('0.5', '1.5', '3'):
                        print('  %d 件、門檻 %s：%s' % (n, m, show(R, 'rl' + m)), flush=True)
    else:
        z = np.load(sys.argv[2]); w = [z[k] for k in z.files]; mg = (0.5, 1.5, 3.0)
        with mp.get_context('fork').Pool(int(sys.argv[6])) as pool:
            R = [x for y in pool.imap_unordered(one, cases(int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), 4, w, mg)) for x in y]
        for m in ('0.5', '1.5', '3'):
            print('門檻 %s：%s' % (m, show(R, 'rl' + m)))
        if len(sys.argv) > 7:
            open(sys.argv[7], 'w').write('\n'.join(json.dumps(r, default=float) for r in R) + '\n')
