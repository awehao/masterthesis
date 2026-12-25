#!/usr/bin/env python3
"""會車層用的行人估計（12/25；預設關，YS_PEDS=scan）：直接看雷射輪廓的左右邊緣，知道哪一邊是被切掉的。
原因：車體柱子擋住雷射四個方向（45／135／225／315° 各 ±10°）。物體被切到時，平均點會滑動 ⇒ 靜物像在走、行人速度估錯
（離線量：會車層用到的行人速度 22% 誤差超過 0.12 m/s，其中四成在盲區邊、近三成是兩人靠近被併成一群）。
做法：
  1. 掃描點去掉地圖牆，依相鄰光束的距離跳變切成一段一段；段的左右端：旁邊那條光束看得更遠＝真的邊緣；
     旁邊是盲區或更近的東西＝被切掉，那一邊不能用。
  2. 每個物體一個等速卡爾曼濾波：兩邊都真 ⇒ 量兩端中點；只有一邊真 ⇒ 用那一端加上記住的半寬；都不真 ⇒ 只更新遠近。
  3. 有沒有在走：近 2 s 的淨位移（同 yield_topo）＋「1–3 s 前這裡是空的／剛才在的地方現在空了」的證據。
輸入 scan(t, (x,y,yaw), ranges, angle_min, angle_inc) 每次掃描一次；step(t, q, obs) 每拍一次（obs 只用來把沒被認定在走的「移動點」改標靜物）。
邊緣是否被遮擋的概念見延伸目標追蹤（Granström 等 2017 綜述）；門檻為本專題自訂。"""
import math
import os
import types

import numpy as np

import yield_side as YS
import yield_topo as YT

_f = lambda k, d: float(os.environ.get(k, d))                         # noqa: E731
_c, _h = os.environ.get('SP_BLIND', '45,135,225,315:10').split(':')   # 盲區中心與半寬（度；同 scan_relay 的啟動設定）
BLIND_C, BLIND_H = [float(x) for x in _c.split(',') if x], float(_h)
RNG, WALL = _f('SP_RNG', '6.0'), _f('SP_WALL', '0.12')                # 用到的最遠距離、離地圖牆多近算牆（m）
JUMP = _f('SP_JUMP', '0.20')                                          # 相鄰兩點距離超過這麼多＋光束間距 ⇒ 分段（m）
W0, G0 = 0.25, 0.16                                                   # 新物體的半寬、表面平均點到中心的遠近差（m）
ST2, ST1, SR2, SR1 = _f('SP_ST2', '0.04'), _f('SP_ST1', '0.07'), _f('SP_SR2', '0.05'), _f('SP_SR1', '0.10')   # 量測標準差：左右（兩邊真／一邊真）、遠近
EDGE_OUT = _f('SP_EDGE_OUT', '0.25')                                  # 邊緣離預測位置超過這麼多 ⇒ 不是這個人的邊（併人、分開）
GATE = _f('SP_GATE', '0.45')
Q, QT = _f('SP_Q', '0.02'), _f('SP_QT', '0.1')                       # 過程雜訊、折返時速度變異數加回多少
LAGS, TOL, HOLD = (1.2, 2.0, 2.8), 0.12, _f('SP_HOLD', '2.5')         # 空位證據：時間差（s）、距離差（m）、證據保留（s）
EVID = os.environ.get('SP_EVID', '1') == '1'
GRULE = int(_f('SP_GRULE', '4'))
WALK_MIN, WALK_KEEP = _f('SP_WALK_MIN', '2.0'), _f('SP_WALK_KEEP', '2.0')   # 確定在走滿這麼久的人，折返／短暫停步時再保留多久（s）
WIDE = _f('SP_WIDE', '0.33')                                          # 半寬超過這麼多＝平面物體：只看得到一邊時追那個角（平面的平均點會隨被切的範圍滑動）


ZV = os.environ.get('NAV_ZERO_OBS_VEL', '0') == '1'                    # 12/25 有無預測的對照（預設關）：行人照樣認得、位置照樣每拍更新，速度一律當 0 ⇒ 會車層、全域規劃都不預測（CBF 由導航節點同一開關處理）


class Trk:
    _id = 0

    def __init__(self, m, t, w, g):
        Trk._id += 1
        self.id, self.t0, self.t, self.seen, self.w, self.g, self.e, self.h = Trk._id, t, t, t, w, g, 0.0, [(t, *m)]
        self.x, self.P = np.r_[m, 0.0, 0.0], np.diag([0.05 ** 2, 0.05 ** 2, 0.04, 0.04])
        self.r, self.nev, self.t_ev, self.still, self.bad, self.mode, self.o = max(YS.R_MIN, w), 0, -1e9, False, 0, 0, {}
        self.walk, self.t_walk, self.t_step = 0.0, -1e9, t

    def shift(self, d):
        """中心的定義變了（半寬、遠近差重估）⇒ 位置與歷史一起平移，不當成走動。"""
        self.x[:2] += d
        self.h = [(a, x + d[0], y + d[1]) for a, x, y in self.h]

    def predict(self, t):
        d = max(0.0, t - self.t)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = d
        G = np.zeros((4, 4))
        for a in (0, 1):
            G[a, a], G[a, a + 2], G[a + 2, a], G[a + 2, a + 2] = Q * d ** 3 / 3, Q * d * d / 2, Q * d * d / 2, Q * d
        self.x, self.P, self.t = F @ self.x, F @ self.P @ F.T + G, t

    def update(self, z, R):
        S = self.P[:2, :2] + R
        Si, y = np.linalg.inv(S), z - self.x[:2]
        self.e += 0.3 * (float(y @ Si @ y) - self.e)
        if self.e > 3.5:                                              # 連續偏離預測＝轉向／折返 ⇒ 放寬速度
            self.P[2, 2] += QT
            self.P[3, 3] += QT
            Si = np.linalg.inv(self.P[:2, :2] + R)
        K = self.P[:, :2] @ Si
        self.x, self.P = self.x + K @ y, self.P - K @ self.P[:2, :]
        self.h.append((self.t, float(self.x[0]), float(self.x[1])))
        while self.t - self.h[0][0] > 2.0:
            self.h.pop(0)

    def moving(self):
        T = self.t - self.h[0][0]
        if T < 0.6:
            return True
        v, n = self.x[2:], max(1, len(self.h) // 5)
        s = max(float(np.linalg.norm(v)), 1e-6)
        a, b = np.mean([k[1:] for k in self.h[:n]], 0), np.mean([k[1:] for k in self.h[-n:]], 0)
        d = (b - a) / max(T * (1.0 - n / max(len(self.h), 1)), 0.3)
        return float(np.linalg.norm(d)) >= YT.NET_V and float(d @ v) / s >= YT.NET_CONS * s or self.e > 3.5


class ScanPeds:
    def __init__(self):
        self.trk, self.G, self.S, self.t_scan = [], [], [], -9.0

    # ------------------------------------------------------------ 掃描 → 段
    def _geom(self, n, amin, ainc):
        if getattr(self, '_n', None) != (n, amin, ainc):
            self._n = (n, amin, ainc)
            b = np.degrees(amin + ainc * np.arange(n)) % 360.0
            self.blind = np.any([np.minimum((b - c) % 360.0, 360.0 - (b - c) % 360.0) <= BLIND_H for c in BLIND_C], axis=0) if BLIND_C else np.zeros(n, bool)
        return self.blind

    def _segments(self, q, rg, amin, ainc):
        """回 [(左端光束, 右端光束, 點, 左邊真?, 右邊真?)]；光束角度遞增＝逆時針 ⇒ 索引大的一端在左。"""
        n = len(rg)
        blind = self._geom(n, amin, ainc)
        a = q[2] + amin + ainc * np.arange(n)
        ok = np.isfinite(rg) & (rg > 0.12) & (rg < RNG) & ~blind
        r = np.where(ok, rg, 0.0)
        P = np.c_[q[0] + r * np.cos(a), q[1] + r * np.sin(a)]
        hit = ok.copy()
        hit[ok] = YT._clear_grid(P[ok]) > WALL                        # 地圖牆的點不算
        idx = np.nonzero(hit)[0]
        if not len(idx):
            return [], P, ok
        d = np.linalg.norm(np.diff(P[idx], axis=0), axis=1)
        cut = np.nonzero((np.diff(idx) > 2) | (d > JUMP + 1.5 * ainc * r[idx[1:]] * np.diff(idx)))[0]
        seg = [s for s in np.split(idx, cut + 1)]
        if len(seg) > 1 and idx[0] + n - idx[-1] <= 2 and np.linalg.norm(P[idx[0]] - P[idx[-1]]) < JUMP + 0.1:   # 接起 ±180° 兩頭
            seg[0] = np.r_[seg.pop(), seg[0]]
        out = []
        for s in seg:
            e = []
            for i, step in ((s[-1], 1), (s[0], -1)):                  # 左端（逆時針側）、右端
                j, true = (i + step) % n, True
                if blind[j]:
                    true = False
                elif ok[j] and r[j] < r[i] - 0.10:                    # 旁邊更近 ⇒ 被別的東西擋住
                    true = False
                elif ok[j] and not hit[j] and abs(r[j] - r[i]) < 0.15:   # 貼著牆，分不清
                    true = False
                e.append(true)
            out.append([int(s[0]), int(s[-1]), P[s], e[0], e[1]])
        return out, P, ok

    def _merge(self, seg, q, n, rg):
        """同一個物體被盲區或前面的人切成兩段（中間光束都是盲區／更近的東西、兩側遠近差不多）⇒ 併回來。"""
        if len(seg) < 2:
            return seg
        out = [seg[0]]
        for s in seg[1:] + [None]:
            if s is None:
                break
            p = out[-1]
            gap = (s[0] - p[1]) % n
            a, b = p[2][-1], s[2][0]
            if not p[3] and not s[4] and gap <= 24 and np.linalg.norm(a - b) < 0.55 and np.linalg.norm(p[2][0] - s[2][-1]) < 1.7:
                ra, rb = np.linalg.norm(a - q[:2]), np.linalg.norm(b - q[:2])
                mid = [(p[1] + k) % n for k in range(1, gap)]
                if all(self.blind[j] or (np.isfinite(rg[j]) and rg[j] < max(ra, rb) + 0.1) for j in mid):
                    out[-1] = [p[0], s[1], np.vstack([p[2], s[2]]), s[3], p[4]]
                    continue
            out.append(s)
        return out

    # ------------------------------------------------------------ 追蹤
    def scan(self, t, q, rg, amin, ainc):
        q, rg = np.asarray(q, float), np.asarray(rg, float)
        if t < self.t_scan - 1e-6:
            self.__init__()
        self.t_scan = t
        seg, P, ok = self._segments(q, rg, amin, ainc)
        self.hits = P[ok]                                             # 這筆掃描打到的點（地圖座標，含牆）：路徑磨平時看離障礙多遠（path_smooth.py）
        seg = [s for s in self._merge(seg, q, len(rg), rg) if len(s[2]) >= 2 and np.linalg.norm(s[2][0] - s[2][-1]) < 2.0]
        for k in self.trk:
            k.predict(t)
        M = []
        for s in seg:                                                 # 每段的幾何：視線方向 u、左右方向 n（左＝正）
            Q_ = s[2]
            m = Q_.mean(0) - q[:2]
            u = m / max(float(np.linalg.norm(m)), 1e-6)
            n_ = np.array([-u[1], u[0]])
            half = 0.5 * ainc * float(np.linalg.norm(m))
            l, r_ = (Q_ - q[:2]) @ n_, (Q_ - q[:2]) @ u
            M.append(dict(u=u, n=n_, L=float(l[-1]) + half, R=float(l[0]) - half, rL=float(r_[-1]), rR=float(r_[0]), rm=float(r_.mean()), E={1: q[:2] + (float(l[-1]) + half) * n_ + float(r_[-1]) * u, -1: q[:2] + (float(l[0]) - half) * n_ + float(r_[0]) * u}, tl=s[3], tr=s[4], P=Q_, k=len(Q_)))
        pairs = []
        for i, k in enumerate(self.trk):
            c = k.x[:2] - q[:2]
            for j, m in enumerate(M):
                l, rr = float(c @ m['n']), float(c @ m['u'])
                dl = max(m['R'] - (l + k.w), (l - k.w) - m['L'], 0.0) # 左右區間沒重疊多少
                dc = min(abs(l - 0.5 * (m['L'] + m['R'])), abs(l + k.w - m['L']) if m['tl'] else 9.0, abs(l - k.w - m['R']) if m['tr'] else 9.0)
                dr = abs(rr - k.g - m['rm'])
                d = math.hypot(dc if (m['tl'] or m['tr']) else 0.5 * dc, dr) + 2.0 * dl
                if d < GATE:
                    pairs.append((d, i, j))
        pairs.sort()
        own, used = {}, {}
        for d, i, j in pairs:                                         # 一人一段；一段可以給兩個人（靠在一起時）
            if i in own or len(used.get(j, [])) >= 2:
                continue
            own[i] = j
            used.setdefault(j, []).append(i)
        for i, j in own.items():
            k, m = self.trk[i], M[j]
            c = k.x[:2] - q[:2]
            l, tl, tr = float(c @ m['n']), m['tl'], m['tr']
            if len(used[j]) > 1:                                      # 兩人併成一段：各用自己外側的邊
                o = [z for z in used[j] if z != i][0]
                lo = float((self.trk[o].x[:2] - q[:2]) @ m['n'])
                tl, tr = tl and l > lo, tr and l < lo
            W = 0.5 * (m['L'] - m['R'])
            if tl and abs(l + k.w - m['L']) > EDGE_OUT and not (tr and abs(W - k.w) < 0.1):
                tl = False
            if tr and abs(l - k.w - m['R']) > EDGE_OUT and not (m['tl'] and abs(W - k.w) < 0.1):
                tr = False
            if tl and tr:
                zl, zr = 0.5 * (m['L'] + m['R']), 0.5 * (m['rL'] + m['rR'])
                if k.mode in (1, -1):                                 # 剛才只看得到一邊、現在兩邊都看得到 ⇒ 半寬改了造成的中心平移不算速度
                    k.shift(-k.mode * (W - k.w) * m['n'] + (zr - m['rm'] - k.g) * m['u'])
                    k.w, k.g = W, zr - m['rm']
                k.w += 0.25 * (W - k.w)
                k.g += 0.25 * (zr - m['rm'] - k.g)
                st, sr, k.bad, k.mode = ST2, SR2, 0, 2
                k.o = {a: q[:2] + zr * m['u'] + zl * m['n'] - m['E'][a] for a in (1, -1)}
                k.r += 0.15 * (float(np.clip(max(W, YS.R_MIN), YS.R_MIN, 0.85)) - k.r)
            elif tl or tr:
                md = 1 if tl else -1
                if W > k.w:                                           # 看到的已經比記住的寬
                    k.shift(-md * (W - k.w) * m['n'])
                    k.w, k.o = W, {}
                zl, zr, st, sr, k.bad = (m['L'] - k.w if tl else m['R'] + k.w), m['rm'] + k.g, ST1, SR1, 0
                if k.w > WIDE:                                        # 平面物體：中心＝那個角＋上次兩邊都看得到時的相對位置（世界座標）
                    if md not in k.o or (k.mode == -md and np.linalg.norm(m['E'][md] + k.o[md] - k.x[:2]) > 0.15):
                        k.o[md] = k.x[:2] - m['E'][md]
                    z_ = m['E'][md] + k.o[md] - q[:2]
                    zl, zr, sr = float(z_ @ m['n']), float(z_ @ m['u']), SR2
                k.mode = md
            else:
                zl, zr, st, sr = float((k.x[:2] - q[:2]) @ m['n']), m['rm'] + k.g, 0.6, SR1
                k.bad += 1
                if m['tl'] and m['tr'] and k.bad > 5:                 # 邊緣一直對不上 ⇒ 重新認
                    k.shift((0.5 * (m['L'] + m['R']) - zl) * m['n'] + (0.5 * (m['rL'] + m['rR']) - zr) * m['u'])
                    k.w, k.g, k.bad = W, 0.5 * (m['rL'] + m['rR']) - m['rm'], 0
                    continue
            B = np.c_[m['u'], m['n']]
            k.update(q[:2] + zr * m['u'] + zl * m['n'], B @ np.diag([sr ** 2, st ** 2]) @ B.T)
            k.seen, k.pts = t, m['P']
        for j, m in enumerate(M):
            if j in used or m['k'] < 3:
                continue
            W = 0.5 * (m['L'] - m['R'])
            if m['tl'] and m['tr']:
                zl, zr, w, g = 0.5 * (m['L'] + m['R']), 0.5 * (m['rL'] + m['rR']), W, 0.5 * (m['rL'] + m['rR']) - m['rm']
            else:
                w, g = max(W, W0), G0
                zl, zr = (m['L'] - w if m['tl'] else m['R'] + w if m['tr'] else 0.5 * (m['L'] + m['R'])), m['rm'] + g
            k = Trk(q[:2] + zr * m['u'] + zl * m['n'], t, w, g)
            k.pts, k.mode = m['P'], 2 if m['tl'] and m['tr'] else 1 if m['tl'] else -1 if m['tr'] else 0
            self.trk.append(k)
        self.trk = [k for k in self.trk if t - k.seen < 1.2]
        if EVID:
            self._evidence(t, q, rg, P[ok], amin, ainc)

    def _evidence(self, t, q, rg, P, amin, ainc):
        self.S.append((t, tuple(q), np.where(self.blind, np.inf, rg), P))
        while t - self.S[0][0] > max(LAGS) + 0.3:
            self.S.pop(0)

        def seen(A, s):
            _, p, r, _ = s
            d = np.hypot(A[:, 0] - p[0], A[:, 1] - p[1])
            i = np.rint(((np.arctan2(A[:, 1] - p[1], A[:, 0] - p[0]) - p[2] - amin) % (2 * math.pi)) / ainc).astype(int)
            R = np.stack([r[(i + k) % len(r)] for k in range(-2, 3)])
            fin = np.isfinite(R).all(0)
            return fin & (np.where(fin, R.min(0), 0.0) > d + TOL), (np.abs(R - d) <= TOL).any(0)
        old = [s for s in (min(self.S, key=lambda z: abs(z[0] - (t - L))) for L in LAGS)]
        old = [s for s, L in zip(old, LAGS) if abs(s[0] - (t - L)) < 0.15]
        for k in self.trk:
            if k.seen != t:
                continue
            ev, vis = False, 0
            for s in old:
                B = s[3][np.hypot(*(s[3] - k.pts.mean(0)).T) < k.w + 0.35]
                for A, z in ((k.pts, s), (B, self.S[-1])):
                    if len(A):
                        fr, oc = seen(A, z)
                        n, v = int(fr.sum()), int((fr | oc).sum())
                        vis += v
                        ev |= n >= 2 and n >= 0.4 * v
            k.nev = k.nev + 1 if ev else 0
            if k.nev >= 2:
                k.t_ev, k.still = t, False
            elif len(old) == len(LAGS) and vis >= 4 and not ev and t - k.t_ev >= HOLD:
                k.still = True

    def step(self, t, q, obs=None):
        """每拍：回傳前把在走的人外推到現在（不動追蹤狀態——掃描的時刻可能比控制拍早一點）。"""
        q = np.asarray(q[:2], float)
        G = []
        for k in self.trk:
            if t - k.t0 < YT.KF_MIN_AGE or not self._walks(k, t):
                continue
            x = np.r_[k.x[:2] + max(t - k.t, 0.0) * k.x[2:], (0.0, 0.0) if ZV else k.x[2:]]
            if np.linalg.norm(x[:2] - q) < YT.SEE_R:
                G.append(types.SimpleNamespace(id=k.id, x=x, r=k.r, w=k.w, t0=k.t0, seen=k.seen))
        self.G = G

    @staticmethod
    def _walks(k, t):
        """在走：最近有空位證據（折返時速度會暫時接近 0，仍算人）；或速度、淨位移都夠而且沒被判成靜物。"""
        sp = float(np.linalg.norm(k.x[2:]))
        if GRULE in (2, 3) and EVID and t - k.t_ev <= HOLD:
            return GRULE == 2 or sp >= 0.03 or t - k.t_ev <= 1.0
        ok = sp >= YT.V_MIN and k.moving() and not (EVID and k.still)
        if ok:
            k.walk, k.t_walk = k.walk + min(max(t - k.t_step, 0.0), 0.1), t
        k.t_step = t
        return ok or (GRULE == 4 and k.walk >= WALK_MIN and t - k.t_walk <= WALK_KEEP)

    def pack(self, X0):
        """給全身控制器的會車層（隨導航前端訊息送）：機器人座標的 [編號, x, y, vx, vy, 半徑, 半寬, 追了多久]。X0＝(x, y, yaw)。"""
        c, s = math.cos(X0[2]), math.sin(X0[2])
        out = []
        for k in self.G:
            dx, dy, vx, vy = k.x[0] - X0[0], k.x[1] - X0[1], k.x[2], k.x[3]
            out.append([int(k.id)] + [round(float(z), 4) for z in (c * dx + s * dy, -s * dx + c * dy, c * vx + s * vy, -s * vx + c * vy, k.r, k.w)])
        return out

    def static(self, obs):
        """沒被認定在走的「移動點」⇒ 改標靜物（規劃時照靜物避開）。"""
        if not obs:
            return obs
        C = [(k.x[:2], k.w + 0.35) for k in self.G]
        return [o if o.get('static') or any(math.hypot(o['x'] - c[0], o['y'] - c[1]) < r for c, r in C) else {**o, 'static': True, 'vx': 0.0, 'vy': 0.0} for o in obs]


class ExtPeds(ScanPeds):
    """全身控制器端：行人由導航前端算好送來（feed），這裡只外推；超過 0.5 s 沒更新 ⇒ 退回用障礙清單估（yield_topo.Peds）。"""
    def __init__(self):
        super().__init__()
        self.W, self.t_w, self.fb = [], -9.0, YT.Peds()

    def feed(self, t, X0, walk):
        """walk＝pack() 的輸出；X0＝擷取當下的機器人位姿（世界）。"""
        c, s = math.cos(X0[2]), math.sin(X0[2])
        old = {k.id: k for k in self.W}
        self.W = [types.SimpleNamespace(id=int(w[0]), x=np.array([X0[0] + c * w[1] - s * w[2], X0[1] + s * w[1] + c * w[2], c * w[3] - s * w[4], s * w[3] + c * w[4]], float),
                                        r=float(w[5]), w=float(w[6]), t0=old[int(w[0])].t0 if int(w[0]) in old else t - YT.KF_MIN_AGE, seen=t) for w in walk]
        self.t_w = t

    def step(self, t, q, obs=None):
        self.fb.step(t, np.asarray(q[:2], float), obs)
        self.ext = 0.0 <= t - self.t_w <= 0.5
        if not self.ext:
            self.G = self.fb.G
            return
        self.G = []
        for k in self.W:
            z = types.SimpleNamespace(**vars(k))
            z.x = np.r_[k.x[:2] + (t - self.t_w) * k.x[2:], k.x[2:]]
            self.G.append(z)

    def static(self, obs):
        return super().static(obs) if getattr(self, 'ext', False) else obs
