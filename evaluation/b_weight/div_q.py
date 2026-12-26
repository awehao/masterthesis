#!/usr/bin/env python3
"""分工的強化學習（12/26 晚）：從 div_learn.py 收的資料學「這種分工在這個格局做得成的機率、要多久」（選項的價值），再拿沒看過的格局比。
比的對象：現行規則（沿桌邊、紙上代價最低）／紙上最快（所有做法裡估計時間最短）／學出來的（時間＋失敗代價最小）／事後挑最好的（上限）。
用法（.venv-dl0）：div_q.py cv <options.jsonl> [折數]（依格局分組交叉驗證）／ test <options.jsonl>（100～4999 訓練、5000 起測試）"""
import json
import math
import os
import sys

import numpy as np

ARM_X, V_NAV, C_FAIL = 0.10, 0.26, float(os.environ.get('C_FAIL', '100')); wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi   # noqa: E731


def held(o):
    return bool(o.get('t_bm') is not None and o.get('short', 99) <= 5.5 and (o.get('lat_in') or 0.0) <= 10.0)


def ok(o):
    return o.get('end') == 'ok' and held(o)


def bdist(P, B):
    """每個點到最近方盒（俯視）的距離。"""
    P = np.atleast_2d(np.asarray(P, float))
    if not len(B):
        return np.full(len(P), 9.0)
    d = np.maximum(np.abs(P[:, None, :] - B[None, :, :2]) - B[None, :, 2:4] / 2, 0.0); return np.hypot(d[..., 0], d[..., 1]).min(1)


def feats(m, r):
    c = np.array(m['cyl']); b = np.array(r['base'][:2]); th = r['base'][2]; a = np.array(r['a']); psi = math.atan2(a[1], a[0]); brg = math.atan2(*(c - b)[::-1]); rho = float(np.hypot(*(c - b))); B = np.array(m['boxes'], float); T = np.array([m['tab']], float); tall = B[B[:, 4] > 0.50] if len(B) else B
    P = np.c_[r['px'], r['py']]; k0 = 20; d = np.diff(P, axis=0); L = np.hypot(*d.T); h = np.arctan2(d[:, 1], d[:, 0]); g = L > 0.02; h_in = float(np.arctan2(*(P[k0] - P[k0 - 3])[::-1])) if np.hypot(*(P[k0] - P[k0 - 3])) > 0.02 else th; h_out = float(np.arctan2(*(P[k0 + 3] - P[k0])[::-1])) if np.hypot(*(P[k0 + 3] - P[k0])) > 0.02 else h_in
    dh = np.abs(wrap(np.diff(h))) * (g[1:] & g[:-1]); C = bdist(P, B); Ct = bdist(P, T); arm = b + ARM_X * np.array([math.cos(th), math.sin(th)]); seg = arm + np.linspace(0, 1, 9)[:, None] * (c - arm); pre = c - np.linspace(0.0, 0.25, 6)[:, None] * a
    t = np.where(np.abs(a) > 1e-6, ((np.sign(-a) * T[0, 2:4] / 2) - (c - T[0, :2])) / np.where(np.abs(a) > 1e-6, -a, 1), 9.0); over = float(np.min(np.abs(t)))          # 手從桌邊伸進來，在桌面上方走多遠
    f = [r['v'], r['v'] < 0.05, r['typ'] == 'edge', r['flip'], rho, float(np.hypot(*(c - arm))), math.log(max(r['sig'], 1e-3)), math.sin(th - brg), math.cos(th - brg), abs(wrap(th - brg)), math.sin(psi - brg), math.cos(psi - brg), abs(wrap(psi - brg)), math.sin(psi - th), math.cos(psi - th),
         *(x for x in np.array(r['q']) / 2.0), math.sin(h_in - th), math.cos(h_in - th), math.sin(h_out - h_in), math.cos(h_out - h_in), math.sin(h_in - brg), math.cos(h_in - brg), dh[:10].sum(), dh[10:16].sum(), dh[16:24].sum(), dh[24:].sum(), dh.max(),
         *(min(x, 1.0) for x in (C[:10].min(), C[10:16].min(), C[16:24].min(), C[24:].min(), Ct[:16].min(), Ct[16:24].min(), Ct[24:].min(), bdist(b, B)[0], bdist(b, T)[0], bdist(seg, tall)[0:].min(), bdist(pre, tall).min())), min(over, 1.0), min(L[:k0].sum(), 2.0), min(L[k0:].sum(), 1.2), min(r['L0'], 8.0) / 4, min(r['L1'], 8.0) / 4]
    return np.array(f, float)


def load(f):
    M, R = {}, {}
    for l in open(f):
        r = json.loads(l)
        if r.get('meta') == 1:
            M[r['i']] = r
        else:
            R.setdefault(r['i'], []).append(r)
    out = []
    for i in sorted(R):
        L = R[i]
        if any('例外' in str(x.get('end')) for x in L):
            L = [x for x in L if '例外' not in str(x.get('end'))]
        if not L:
            continue
        T0 = np.array([(x['L0'] + x['L1']) / V_NAV for x in L]); y = np.array([ok(x) for x in L]); T = np.array([x['T_all'] if ok(x) else np.nan for x in L]); edge = [q for q, x in enumerate(L) if x['typ'] == 'edge']
        est = T0 + np.array([{0.01: 3.0}.get(x['v'], 1.0) for x in L])       # 紙上估計：路長＋停下來多花的時間
        out.append(dict(i=i, m=M[i], L=L, F=np.array([feats(M[i], x) for x in L]), T0=T0, y=y, T=T, rule=min(edge, key=lambda q: L[q]['cost']) if edge else None, paper=int(np.argmin(est))))
    return out, M


def fit(G, seeds=6, hid=64, ep=60, wd=3e-2):
    """一組小網路（平均）：成功機率（交叉熵）＋成功時多花的時間（平滑絕對值誤差）。"""
    import torch
    torch.set_num_threads(3); X = np.concatenate([g['F'] for g in G]); y = np.concatenate([g['y'] for g in G]).astype(np.float32); dT = np.concatenate([g['T'] - g['T0'] for g in G]); mu, sd = X.mean(0), X.std(0) + 1e-3; t0 = np.nanmedian(dT); have = np.isfinite(dT); X_ = torch.tensor(((X - mu) / sd).clip(-4, 4), dtype=torch.float32)
    Y_ = torch.tensor(y); D_ = torch.tensor(np.where(have, (dT - t0) / 5.0, 0.0).clip(-3, 5), dtype=torch.float32); H_ = torch.tensor(have.astype(np.float32)); N = []
    for s in range(seeds):
        torch.manual_seed(s); net = torch.nn.Sequential(torch.nn.Linear(X.shape[1], hid), torch.nn.SiLU(), torch.nn.Dropout(0.2), torch.nn.Linear(hid, hid), torch.nn.SiLU(), torch.nn.Dropout(0.2), torch.nn.Linear(hid, 2)); op = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=wd); n = len(X); bs = 128
        sch = torch.optim.lr_scheduler.CosineAnnealingLR(op, ep * max(n // bs, 1) + 1)
        for _ in range(ep):
            for b in torch.randperm(n).split(bs):
                if len(b) < 8:
                    continue
                o = net(X_[b] + 0.05 * torch.randn_like(X_[b])); l = torch.nn.functional.binary_cross_entropy_with_logits(o[:, 0], Y_[b]) + 0.5 * (torch.nn.functional.smooth_l1_loss(o[:, 1], D_[b], reduction='none') * H_[b]).sum() / H_[b].sum().clamp(min=1); op.zero_grad(); l.backward(); op.step(); sch.step()
        net.eval(); N.append(net)

    def pred(F):
        x = torch.tensor(((F - mu) / sd).clip(-4, 4), dtype=torch.float32)
        with torch.no_grad():
            O = torch.stack([n_(x) for n_ in N])
        return torch.sigmoid(O[..., 0]).mean(0).numpy(), O[..., 1].mean(0).numpy() * 5.0 + t0
    return pred


def auc(p, y):
    a, b = p[y], p[~y]; return float((a[:, None] > b[None]).mean() + 0.5 * (a[:, None] == b[None]).mean()) if len(a) and len(b) else float('nan')


def judge(G, pred, edge_only=False):
    """每種格局各方法挑哪個，回 [(格局, 各方法成功否, 各方法時間)]。"""
    out = []
    for g in G:
        p, d = pred(g['F']); U = p * (g['T0'] + d) + (1 - p) * (g['T0'].min() + C_FAIL)
        if edge_only:
            U = np.where([x['typ'] == 'edge' for x in g['L']], U, 9e9)
        k = int(np.argmin(U)); best = int(np.nanargmin(g['T'])) if g['y'].any() else None; out.append(dict(i=g['i'], rule=g['rule'], paper=g['paper'], rl=k, best=best, g=g, p=p))
    return out


def show(J):
    n = len(J); s = {h: np.array([j[h] is not None and bool(j['g']['y'][j[h]]) for j in J]) for h in ('rule', 'paper', 'rl', 'best')}; T = {h: np.array([j['g']['T'][j[h]] if s[h][q] else np.nan for q, j in enumerate(J)]) for h in s}; nm = dict(rule='現行規則（沿桌邊）', paper='紙上最快的分工', rl='學出來的分工', best='事後挑最好的')
    print('%d 種沒看過的格局' % n)
    for h in ('rule', 'paper', 'rl', 'best'):
        c = s[h] & s['rl']; print('  %-10s 夾到 %3d／%d（%.0f%%）；跟學出來的都成功的 %d 種：%.1f 秒（學出來的 %.1f）' % (nm[h], s[h].sum(), n, 100 * s[h].mean(), c.sum(), np.nanmean(T[h][c]) if c.any() else 0, np.nanmean(T['rl'][c]) if c.any() else 0))
    for h in ('rule', 'paper'):
        a, b = (s['rl'] & ~s[h]).sum(), (~s['rl'] & s[h]).sum(); from math import comb; m = a + b; pv = min(1.0, 2 * sum(comb(m, q) for q in range(min(a, b) + 1)) / 2 ** m) if m else 1.0; print('  對%s：學出來的多救 %d 種、多失敗 %d 種（配對檢定 p=%.3g）' % (nm[h], a, b, pv))
    p = np.concatenate([j['p'] for j in J]); y = np.concatenate([j['g']['y'] for j in J]); print('  成敗分辨力（0.5＝亂猜、1＝全對）%.2f；全部選項成功 %.0f%%' % (auc(p, y), 100 * y.mean()))


if __name__ == '__main__':
    G, M = load(sys.argv[2]); print('資料：%d 種格局（另有 %d 種起點／下一站被擋或沒有任何做法），%d 次實際操作' % (len(G), len(M) - len(G), sum(len(g['L']) for g in G)))
    if sys.argv[1] == 'cv':
        K = int(sys.argv[3]) if len(sys.argv) > 3 else 5; g_ = np.random.default_rng(0); fo = g_.permutation(len(G)) % K; J = []
        for k in range(K):
            J += judge([g for g, f in zip(G, fo) if f == k], fit([g for g, f in zip(G, fo) if f != k]))
        show(J)
    else:
        tr, te = [g for g in G if g['i'] < 5000], [g for g in G if g['i'] >= 5000]; print('訓練 %d 種、測試 %d 種' % (len(tr), len(te))); show(judge(te, fit(tr)))
