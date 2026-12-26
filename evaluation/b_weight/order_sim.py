#!/usr/bin/env python3
"""整趟層級的快速模擬（12/26，Howard「分工在不同環境、障礙物、格局、任務順序下應該不一樣」）：先做哪一件、從哪一側夾、邊走邊夾還是停下來伸手、有人在就換還是等。
用途：量「完美知道未來」比現在的系統、比規則版好多少（＝強化學習最多能贏多少），差距夠大才訓練；同一個環境也拿來訓練。
簡化（數字的來源）：車沿最短路以 0.26 m/s 走（導航名目）；邊走邊夾＝沿桌邊 1.19 m 直線經過、多花 T_MOVE 秒，停下來伸手多花 T_STOP 秒（正式控制器離線閉迴路量的）；抽屜整套 T_DRAWER 秒（Isaac 新版）。
  車中心離家具 ≥0.42 m、手臂搆得到＝車中心離圓柱 ≤0.62 m（IK 實測 0.68 為極限）。人擋住＝離那條經過線或站位 <0.65 m。人在家裡走動、停在某處一陣子（不是針對機器人）。
用法：order_sim.py room <格局數> <工作數>  ／ rules <起始編號> <格局數> <工作數> ／ vary <起始編號> <格局數> <工作數> ／ show <編號>"""
import json
import math
import os
import sys

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import div_ceiling as D                                              # noqa: E402
V, T_MOVE, T_STOP, T_DRAWER, RES = 0.26, float(os.environ.get('T_MOVE', '1.3')), float(os.environ.get('T_STOP', '7.0')), 44.0, 0.10
R_BLK, T_ABORT, SEE = 0.65, 30.0, 8.0
DOOR, DRAWER = np.array([0.5, 0.95]), np.array([-3.5, 10.3]); X0, Y0, NXG, NYG = -5.0, 0.2, 101, 124


class World:
    """一種格局：可走格點、各地點的最短路場、每件工作的做法清單。"""

    def __init__(self, i, n_jobs=2):
        f, cx = D.make_scene(i); S = json.load(open(f)); self.i = i; self.box = [(np.array(o['c'][:2]), np.array(o['s'][:2]) / 2) for o in S['walls'] + S['furniture']]; g = np.random.default_rng(9100 + i)
        gx, gy = np.meshgrid(X0 + RES * np.arange(NXG), Y0 + RES * np.arange(NYG)); self.P = np.c_[gx.ravel(), gy.ravel()]; self.free = (self.clr(self.P) >= 0.42); idx = np.arange(NXG * NYG).reshape(NYG, NXG); fr = self.free.reshape(NYG, NXG); r, c, w = [], [], []
        for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
            a = idx[:NYG - dy, max(0, -dx):NXG - max(0, dx)]; b = idx[dy:, max(0, dx):NXG - max(0, -dx)]; k = fr[:NYG - dy, max(0, -dx):NXG - max(0, dx)] & fr[dy:, max(0, dx):NXG - max(0, -dx)]; r.append(a[k]); c.append(b[k]); w.append(np.full(int(k.sum()), RES * math.hypot(dx, dy)))
        r, c, w = map(np.concatenate, (r, c, w)); self.G = coo_matrix((np.r_[w, w], (np.r_[r, c], np.r_[c, r])), shape=(NXG * NYG,) * 2).tocsr()
        self.jobs = [dict(name='cyl', opts=self.options(np.array(cx['cyl']), next(o for o in S['furniture'] if o['name'] == 'coffee_table')))]
        ex = [o for o in S['furniture'] if o['name'] in ('tv_stand', 'media_cabinet', 'end_table_a', 'end_table_b', 'cabinet_b')]
        for o in [ex[k] for k in g.permutation(len(ex))[:max(n_jobs - 2, 0)]]:                                   # 多幾件：其他家具上靠外側 8 cm 的東西
            sx = 1.0 if o['c'][0] < 0 else -1.0; self.jobs.append(dict(name=o['name'], opts=self.options(np.array([o['c'][0] + sx * (o['s'][0] / 2 - 0.08), o['c'][1] + float(g.uniform(-0.3, 0.3)) * o['s'][1]]), o)))
        self.jobs.append(dict(name='drawer', opts=[dict(mode='drawer', a=DRAWER, b=DRAWER, dur=T_DRAWER, seg=(DRAWER, DRAWER))])); self.ok = all(j['opts'] for j in self.jobs) and self.free[self.ix(DOOR)] and self.free[self.ix(DRAWER)]
        if not self.ok:
            return
        self.O = [dict(o, job=j) for j, J in enumerate(self.jobs) for o in J['opts']]; pts = [o['a'] for o in self.O] + [DOOR]; self.F = dijkstra(self.G, indices=[self.ix(p) for p in pts], directed=False)   # 每個做法起點、門口的最短路場
        self.ok = all(np.isfinite(self.F[k][self.ix(DOOR)]) for k in range(len(self.O)))
        self.spots = self.interest(S, g)

    def clr(self, P):
        P = np.atleast_2d(P); d = np.full(len(P), 9.0)
        for c, h in self.box:
            d = np.minimum(d, np.hypot(*np.maximum(np.abs(P - c) - h, 0.0).T))
        return d

    def ix(self, p):
        j, i = int(round((p[0] - X0) / RES)), int(round((p[1] - Y0) / RES)); k = min(max(i, 0), NYG - 1) * NXG + min(max(j, 0), NXG - 1)
        if not self.free[k]:
            d = np.hypot(*(self.P - np.asarray(p)[:2]).T); d[~self.free] = 9e9; k = int(np.argmin(d))
        return k

    def options(self, c, o):
        """圓柱在 c、放在家具 o 上：每側、每個經過方向的邊走邊夾；每側的停下來伸手。"""
        ce, h = np.array(o['c'][:2]), np.array(o['s'][:2]) / 2; out = []
        for n in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            n = np.array(n, float); ax = 0 if n[0] else 1; edge = ce[ax] + n[ax] * h[ax]; e_ = abs(edge - c[ax]); t = np.array([-n[1], n[0]]); best = {}
            for d in (0.46, 0.50):
                for lat in np.arange(-0.30, 0.301, 0.05):
                    if math.hypot(d + e_, lat) > 0.62:
                        continue
                    b = c + lat * t; b[ax] = edge + n[ax] * d
                    for sg in (1.0, -1.0):
                        if (sg not in best or abs(lat) < best[sg][0]) and self.clr(b + np.outer(np.arange(-0.85, 0.341, 0.1), sg * t)).min() >= 0.42:
                            best[sg] = (abs(lat), b)
                    if self.clr(b).min() >= 0.42 and ('stop' not in best or abs(lat) < best['stop'][0]):
                        best['stop'] = (abs(lat), b)
            for k, (_, b) in best.items():
                if k == 'stop':
                    out.append(dict(mode='stop', a=b, b=b, dur=T_STOP, seg=(b, b)))
                else:
                    out.append(dict(mode='move', a=b - 0.85 * k * t, b=b + 0.34 * k * t, dur=1.19 / V + T_MOVE, seg=(b - 0.85 * k * t, b + 0.34 * k * t)))
        return out

    def interest(self, S, g):
        """人會停留的地方：桌子、沙發、電視櫃、抽屜櫃、書架旁邊，加上隨機幾處。"""
        L = []
        for o in S['furniture']:
            if o['c'][1] < 0.3 or o['name'].startswith('chair'):
                continue
            for n in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                p = np.array(o['c'][:2]) + np.array(n) * (np.array(o['s'][:2]) / 2 + 0.45)
                if self.clr(p).min() >= 0.27:
                    L.append(p)
        L += [self.P[k] for k in g.choice(np.where(self.free)[0], 6)]; return np.array(L)


def people(W, g, m, t_end=700.0, stay=(8.0, 90.0)):
    """m 個人的位置（每 0.5 秒）：走到某處（0.5 m/s，直線）、停留 stay 之間（對數均勻）、再走。回 [m, T, 2]、已停多久 [m, T]。"""
    n = int(t_end / 0.5); X = np.zeros((m, n, 2)); H = np.zeros((m, n))
    for k in range(m):
        p = W.spots[g.integers(len(W.spots))].copy(); t = 0; rest = float(np.exp(g.uniform(*np.log(stay)))) * float(g.uniform(0, 1)); held = 0.0; tg = None
        while t < n:
            if tg is None:
                X[k, t], H[k, t] = p, held; held += 0.5; rest -= 0.5; t += 1
                if rest <= 0:
                    tg = W.spots[g.integers(len(W.spots))]
            else:
                d = tg - p; L = float(np.hypot(*d)); held = 0.0
                if L <= 0.25:
                    p = tg.copy(); tg = None; rest = float(np.exp(g.uniform(*np.log(stay))))
                else:
                    p = p + d / L * 0.25
                X[k, t] = p; t += 1
    return X, H


def seg_dist(p, a, b):
    d = b - a; L2 = float(d @ d); u = 0.0 if L2 < 1e-9 else np.clip((p - a) @ d / L2, 0.0, 1.0); return np.hypot(*(p - (a + np.multiply.outer(u, d))).T)


class Mission:
    """一趟：從門口進來，把工作做完，回到門口。每秒決定一次要去做哪個做法（或原地等）。"""

    def __init__(self, W, seed, m):
        self.W = W; g = np.random.default_rng(seed); self.X, self.H = people(W, g, m) if m else (np.zeros((0, 1400, 2)), np.zeros((0, 1400))); self.m = m; T = self.X.shape[1]
        self.blk = np.zeros((len(W.O), T), bool)
        for k, o in enumerate(W.O):
            for j in range(m):
                self.blk[k] |= seg_dist(self.X[j], *o['seg']) < R_BLK
        self.reset()

    def reset(self):
        self.t = 0.0; self.p = self.W.ix(DOOR); self.done = np.zeros(len(self.W.jobs), bool); self.tr = 0.0; self.wait = 0.0; self.fail = False; return self

    def tk(self, t=None):
        return min(int((self.t if t is None else t) / 0.5), self.X.shape[1] - 1)

    def go(self, k, dt=1.0):
        """朝做法 k 的起點走 dt 秒（沿最短路場下降）；到了而且沒人擋就做完。k<0＝原地等。"""
        W = self.W
        if k < 0:
            self.t += dt; self.wait += dt; return
        F = W.F[k]; dist = float(F[self.p])
        if dist <= V * dt + 1e-6:
            self.t += dist / V; self.p = W.ix(W.O[k]['a']); n = int(math.ceil(W.O[k]['dur'] / 0.5)); a = self.tk()
            if not self.blk[k][a:a + min(n, 12)].any() if W.O[k]['mode'] != 'drawer' else not self.blk[k][a]:
                self.t += W.O[k]['dur']; self.p = W.ix(W.O[k]['b']); self.done[W.O[k]['job']] = True; self.wait = 0.0
            else:
                self.t += dt; self.wait += dt
            return
        L = V * dt; q = self.p                                         # 沿格點往下走 L
        while L > 1e-6:
            y, x = divmod(q, NXG); best = q
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    a, b = y + dy, x + dx
                    if 0 <= a < NYG and 0 <= b < NXG and F[a * NXG + b] < F[best]:
                        best = a * NXG + b
            if best == q:
                break
            st = F[q] - F[best]
            if st > L and np.random.random() > L / st:                  # 不足一格：機率性前進，平均速度正確
                break
            L -= st; q = best
        self.p = q; self.t += dt

    def finish(self):
        return self.t + float(self.W.F[-1][self.p]) / V


def tour(W, order, t0=0.0, p0=None):
    p, t = W.ix(DOOR) if p0 is None else p0, t0
    for k in order:
        t += W.F[k][p] / V + W.O[k]['dur']; p = W.ix(W.O[k]['b'])
    return t + W.F[-1][p] / V


def seqs(W, done=None):
    """所有「工作順序 × 每件用哪個做法」。"""
    import itertools
    J = [j for j in range(len(W.jobs)) if done is None or not done[j]]; per = {j: [k for k, o in enumerate(W.O) if o['job'] == j] for j in J}; out = []
    for od in itertools.permutations(J):
        out += list(itertools.product(*[per[j] for j in od]))
    return out


def run_fixed(M, order, cap=None):
    """照固定順序與做法走；到了有人擋就等（cap 秒還擋著 ⇒ 整趟中止）。解析式，不逐秒。"""
    W = M.W; p, t = W.ix(DOOR), 0.0
    for k in order:
        t += W.F[k][p] / V; n = 12 if W.O[k]['mode'] != 'drawer' else 1; a = min(int(t / 0.5), M.blk.shape[1] - 1); b = M.blk[k]; w = 0
        while a + w < len(b) - n and b[a + w:a + w + n].any():
            w += 1
        if cap is not None and w * 0.5 > cap:
            return None
        t += w * 0.5 + W.O[k]['dur']; p = W.ix(W.O[k]['b'])
    return t + W.F[-1][p] / V


def best_static(W, moving_only=False, first=None):
    """不看人，整趟最短的順序與做法。"""
    S_ = seqs(W)
    if moving_only:
        S_ = [s for s in S_ if all(W.O[k]['mode'] != 'stop' for k in s)]
    if first is not None:
        S_ = [s for s in S_ if W.O[s[0]]['job'] == first]
    return min(S_, key=lambda s: tour(W, s)) if S_ else None


def rests(W):
    """rest[(k, 剩下的工作集合)]＝做完 k 之後，把剩下的做完再回門口的最短秒數（不看人）。"""
    if hasattr(W, 'rest'):
        return W.rest
    n = len(W.jobs); W.dur = np.array([o['dur'] for o in W.O]); W.oj = np.array([o['job'] for o in W.O]); W.bi = [W.ix(o['b']) for o in W.O]; W.A = np.array([W.F[:-1, b] for b in W.bi]) / V; W.home = W.F[-1][W.bi] / V; W.rest = {}
    for m in range(1 << n):                                           # m＝還沒做的工作
        ks = [k for k in range(len(W.O)) if m >> W.oj[k] & 1]
        for k in range(len(W.O)):
            if m >> W.oj[k] & 1:
                continue
            W.rest[k, m] = W.home[k] if not ks else min(W.A[k][q] + W.dur[q] + W.rest[q, m & ~(1 << W.oj[q])] for q in ks)
    W.tie = np.array([1e-3 * k for k in range(len(W.O))]); return W.rest


def visible(p, X):
    """看得到這個人嗎：8 m 內、同一個房間（或視線穿過客廳與北房之間 2 m 寬的開口）。"""
    d = X - p; r = np.hypot(d[..., 0], d[..., 1]); same = (X[..., 1] < 8.06) == (p[1] < 8.06); xc = p[0] + d[..., 0] * (8.06 - p[1]) / np.where(np.abs(d[..., 1]) < 1e-6, 1e-6, d[..., 1]); return (r <= SEE) & (same | (np.abs(xc) < 0.9))


class Obs:
    """這一秒看得到的：每個做法要走多久、被誰擋著、那個人站多久了……（規則與強化學習共用）。"""

    def __init__(self, M):
        W = M.W; self.rest = rests(W); left = sum(1 << j for j in range(len(W.jobs)) if not M.done[j]); self.left = left; self.ok = np.array([left >> j & 1 for j in W.oj], bool); self.go = W.F[:-1, M.p] / V; self.after = np.array([self.rest[k, left & ~(1 << W.oj[k])] if self.ok[k] else 9e3 for k in range(len(W.O))])
        n, a = len(W.O), M.tk(); self.blk, self.held, self.near = np.zeros(n, bool), np.zeros(n), np.full(n, 6.0); self.appr = np.zeros(n)
        if M.m:
            p = W.P[M.p]; see = visible(p, M.X[:, a])
            for j in np.where(see)[0]:
                x = M.X[j, a]; x0 = M.X[j, max(a - 4, 0)]
                for k in np.where(self.ok)[0]:
                    d = float(seg_dist(x, *W.O[k]['seg'])); d0 = float(seg_dist(x0, *W.O[k]['seg']))
                    if d < self.near[k]:
                        self.near[k], self.appr[k] = d, (d0 - d) / 2.0
                        self.held[k] = M.H[j, a]
                    self.blk[k] |= d < R_BLK
        self.est = self.go + W.dur + self.after                       # 沒人擋的話，選這個做法整趟還要多久


def rule(X):
    """規則：看到某個做法被擋，就當它還要被擋 X 秒；每秒挑「估計整趟剩最短」的做法。X＝0 ⇒ 不理會人（到了再等）。"""
    def f(M, o, cur):
        c = o.est + np.where(o.blk, np.maximum(X - o.go, 0.0), 0.0) + np.where(o.ok, 0.0, 9e4)
        if cur is not None and o.ok[cur]:
            c[cur] -= 1.5                                             # 不為了 1.5 秒以內的差別改主意
        return int(np.argmin(c))
    return f


def play(M, f, t_max=600.0):
    M.reset(); np.random.seed(0); cur = None
    while not M.done.all() and M.t < t_max:
        cur = f(M, Obs(M), cur); M.go(cur)
    return M.finish() if M.done.all() else t_max


def cases(n0, n_lay, n_jobs, per):
    g = np.random.default_rng(n0); out = []
    for i in range(n0, n0 + n_lay):
        W = World(i, n_jobs)
        if W.ok:
            out += [(W, 100000 * q + i, int(g.integers(1, 4))) for q in range(per)]
    return out


def rules(n0, n_lay, n_jobs, per=4, Xs=(0, 8, 15, 25, 40, 70)):
    C = cases(n0, n_lay, n_jobs, per); R = []
    for W, sd, m in C:
        M = Mission(W, sd, m); f = best_static(W); R.append([tour(W, f), run_fixed(M, f)] + [play(M, rule(X)) for X in Xs] + [min(run_fixed(M, s) for s in seqs(W))])
    A = np.array(R); hd = ['沒有人', '一直等'] + ['規則 %d 秒' % X for X in Xs] + ['完美知道未來']; b = A[:, 1] - A[:, -1] > 5
    print('%d 趟（工作 %d 件）；其中 %d 趟有人擋到（一直等比完美多 >5 秒）' % (len(A), n_jobs, b.sum()))
    for h, x in zip(hd, A.T):
        print('  %-14s 平均 %.1f 秒 ｜有人擋到的趟次 %.1f 秒' % (h, x.mean(), x[b].mean() if b.any() else 0))


def room(n_lay, n_jobs, per=6):
    R = []; n_stand = n_move = 0; g = np.random.default_rng(1)
    for i in range(1000, 1000 + n_lay):
        W = World(i, n_jobs)
        if not W.ok:
            n_stand += 1; continue
        a = best_static(W, True, first=0)                             # 現在的系統：先夾茶几、只會邊走邊夾
        f = best_static(W); n_move += a is None
        S_ = seqs(W)
        for q in range(per):
            m = int(g.integers(1, 4)); M = Mission(W, 100000 * q + i, m); now = None if a is None else run_fixed(M, a, T_ABORT); wait = run_fixed(M, a if a is not None else f)
            orc = min(run_fixed(M, s) for s in S_); one = min(run_fixed(M, s) for s in S_ if W.O[s[0]]['job'] == 0); free = tour(W, f); R.append((i, m, now, wait, one, orc, free))
    ok = [r for r in R if r[2] is not None]; print('格局 %d 種能用（%d 種搆不到或走不到）；其中 %d 種只能停下來伸手 ⇒ 現在的系統會中止' % (n_lay - n_stand, n_stand, n_move)); A = np.array([[np.nan if x is None else x for x in r[2:]] for r in R], float)
    print('%d 趟：現在的系統完成 %d（%.0f%%）' % (len(R), len(ok), 100 * len(ok) / len(R)))
    print('平均整趟秒數  沒有人 %.1f ｜一直等 %.1f ｜固定先夾茶几、但知道未來選最好的做法 %.1f ｜順序也自由（完美知道未來）%.1f' % (np.nanmean(A[:, 4]), np.nanmean(A[:, 1]), np.nanmean(A[:, 2]), np.nanmean(A[:, 3])))
    d = A[:, 1] - A[:, 3]; print('一直等 比 完美：平均多 %.1f 秒，多超過 5 秒的占 %.0f%%，這些平均多 %.1f 秒' % (d.mean(), 100 * (d > 5).mean(), d[d > 5].mean() if (d > 5).any() else 0))


def vary(n0, n_lay, n_jobs, per=4):
    """最好的做法隨格局、行人變多少：（一）沒有人時每種格局最好的「先做哪件、從哪一側、邊走邊夾或停下來」；（二）同一種格局換不同行人，最好的做法換不換。"""
    C = cases(n0, n_lay, n_jobs, per); out = []
    for W, sd, m in C:
        S_ = seqs(W); M = Mission(W, sd, m); f = min(S_, key=lambda s: tour(W, s)); T = [run_fixed(M, s) for s in S_]; k = int(np.argmin(T)); g = S_[k]; w = run_fixed(M, f); h = lambda s: dict(first=W.jobs[W.O[s[0]]['job']]['name'], cyl=next(x for x in s if W.O[x]['job'] == 0), mode=W.O[next(x for x in s if W.O[x]['job'] == 0)]['mode'])   # noqa: E731
        a, b = h(f), h(g); o = W.O[a['cyl']]; v = o['b'] - o['a']; n = 'xy'[int(abs(v[1]) > abs(v[0]))] + ('+' if v.sum() > 0 else '-') if o['mode'] == 'move' else 'stop'
        out.append(dict(i=W.i, first=a['first'], mode=a['mode'], how=n, gain=w - T[k], order=a['first'] != b['first'], opt=a['cyl'] != b['cyl'], mode2=b['mode']))
    print(json.dumps(out, default=float))


if __name__ == '__main__':
    if sys.argv[1] == 'vary':
        vary(int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]))
    elif sys.argv[1] == 'rules':
        rules(int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]))
    elif sys.argv[1] == 'room':
        room(int(sys.argv[2]), int(sys.argv[3]))
    else:
        W = World(int(sys.argv[2])); print(W.ok, [(o['mode'], np.round(o['a'], 2).tolist(), np.round(o['b'], 2).tolist(), o['job']) for o in getattr(W, 'O', [])])
