#!/usr/bin/env python3
"""卡住就換路（12/26；預設不用）。
原因：規劃器把車當成半徑 0.33 m，CBF 要車中心離障礙 0.43 m。寬 0.66–0.86 m 的縫，規劃器說能走、CBF 不放行，車就停在縫口。
  Gazebo 280 趟裡沒走到的 10 趟全是這樣（離障礙 0.36–0.41 m，停 54–125 s），而改走別邊多半只多 3–7 m。
做法：離目標還遠，前方 1.5 m 路線的淨空小於 CBF 要的距離，而且那裡左右兩邊的東西真的夾得比 GB_WIDE（0.88 m）窄，再加上下面任一種 ⇒ 卡在窄縫
    GB_T（10）秒都在 GB_R（0.5 m）的範圍裡，旁邊 GB_DPED（2 m）內沒有人在走；
    GB_T2（20）秒都在 GB_R2（1.0 m）的範圍裡（在縫口慢慢來回），不管旁邊有沒有人。
  ⇒ 在前方路上橫著畫一道牆，**只給規劃器看**（跟 plan_scan 一樣改掃描的距離），規劃器就會改走別邊。
  換目標就撤掉；擋了之後沒有別的路（規劃器連續 GB_FAIL 秒沒有新路徑）也撤掉，並且 60 s 內不再畫。
  門口在等一整排人過（門夠寬）不算：換路只會白繞（對照台 n1_office 303）。
不動 GMPC、CBF、Shield、規劃器參數。"""
import math
import os

import numpy as np

_f = lambda k, d: float(os.environ.get(k, d))                         # noqa: E731
FAR, T_CLR = 3.2, 5.0                                                 # 補給沒回來的光束的距離（m，同 plan_scan）、撤掉牆之後補幾秒（代價圖每秒更新一次）


class GapBlock:
    def __init__(self):
        self.T, self.R = _f('GB_T', '10.0'), _f('GB_R', '0.50')       # 幾秒內都沒離開多大的範圍＝卡住（s、m）；停著不動和在縫口來回都算
        self.NEED, self.D_GOAL = _f('GB_NEED', '0.42'), _f('GB_DGOAL', '1.0')   # 前方淨空小於這個才算窄縫（CBF 要 0.43）；離目標不到這個就不管
        self.WIDE = _f('GB_WIDE', '0.88')                             # 兩邊的東西離多近才算窄縫（m；CBF 每邊要 0.43）
        self.AHEAD, self.HALF, self.R_W = _f('GB_AHEAD', '0.47'), 1.0, 0.06     # 牆離車多遠（要大於規劃器半徑，不然起點就在障礙裡）、往左右各延伸多長、牆的粗細
        self.D_PED, self.FAIL, self.NMAX = _f('GB_DPED', '2.0'), _f('GB_FAIL', '4.0'), 4
        self.T2, self.R2 = _f('GB_T2', '20.0'), _f('GB_R2', '1.0')    # 這麼久都沒離開這個範圍：不管旁邊有沒有人在走，都算卡住（在縫口慢慢來回）
        self.hist, self.walls, self.goal, self.t_off, self.log = [], [], None, -1e9, []
        self.old, self.t_old, self.t_now = [], -1e9, 0.0              # 剛撤掉的牆（撤掉後 T_CLR 秒內要讓地圖清得掉）

    def _drop(self, t):
        if self.walls:
            self.old, self.t_old = self.walls, t
        self.walls = []

    def update(self, t, q, goal, path, t_path, pts, peds=()):
        """q：車的位姿；path：規劃器最近一次給的路徑（n×2）、t_path 是收到的時間；pts：看得到的靜物點（地圖座標）；peds：在走的人 [(x, y)]。畫了新的牆回 True。"""
        q, goal, self.t_now = np.asarray(q[:2], float), np.asarray(goal[:2], float), t
        if self.goal is None or float(np.hypot(*(goal - self.goal))) > 0.3:
            self._drop(t)
            self.goal, self.hist, self.t_off = goal.copy(), [], -1e9
        self.hist = [h for h in self.hist if t - h[0] <= self.T2 + 1.0] + [(t, q[0], q[1])]
        if path is None or len(path) < 2:
            return False
        if self.walls and t - t_path > self.FAIL:                     # 擋了之後沒有別的路 ⇒ 撤掉，照原本的
            self.log.append(dict(t=round(t, 2), what='gap_unblock', why='no_path'))
            self._drop(t)
            self.t_off = t + 60.0
            return False
        H = np.array(self.hist)
        if t < self.t_off or len(self.walls) >= self.NMAX or t - H[0, 0] < self.T or float(np.hypot(*(goal - q))) < self.D_GOAL:
            return False
        def still(R):                                                 # 待在半徑 R 裡多久了
            out = np.nonzero(np.hypot(H[:, 1] - q[0], H[:, 2] - q[1]) > R)[0]
            return t - (H[out[-1], 0] if len(out) else H[0, 0])
        near = any(float(np.hypot(p[0] - q[0], p[1] - q[1])) < self.D_PED for p in peds)   # 旁邊有人在走：可能只是在等他過
        if not (still(self.R2) >= self.T2 or (not near and still(self.R) >= self.T)):
            return False
        P, pts = np.asarray(path, float)[:, :2], np.asarray(pts, float).reshape(-1, 2)
        if not len(pts):
            return False
        i0 = int(np.argmin(np.hypot(*(P - q).T)))
        P = np.vstack([q, P[i0:]])
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
        g = np.arange(0.0, min(1.5, s[-1]) + 1e-9, 0.05)
        X = np.c_[np.interp(g, s, P[:, 0]), np.interp(g, s, P[:, 1])]
        c = np.hypot(X[:, None, 0] - pts[None, :, 0], X[:, None, 1] - pts[None, :, 1]).min(1)
        j = int(np.argmin(c))
        if c[j] >= self.NEED:
            return False
        V = pts - X[j]
        dv = np.hypot(*V.T)
        a = int(np.argmin(dv))                                        # 最近的那一邊；另一邊＝方向差 100° 以上的點
        opp = pts[(V @ V[a]) < -0.17 * dv * dv[a]]
        w = float(np.hypot(*(opp - pts[a]).T).min()) if len(opp) else 9.9
        if w >= self.WIDE:                                            # 左右沒有真的夾窄（例：在門口等一整排人過）：換路沒有用
            return False
        far = np.hypot(*(X - q).T)
        k = next((i for i in range(j, len(X)) if far[i] >= self.AHEAD), None)   # 最窄的地方；太靠近車就往前挪
        if k is None:
            return False
        e = X[min(k + 2, len(X) - 1)] - X[max(k - 2, 0)]
        n = np.array([-e[1], e[0]]) / max(float(np.hypot(*e)), 1e-6)
        W = [X[k]]
        for sd in (1.0, -1.0):
            for d in np.arange(0.08, self.HALF + 1e-9, 0.08):
                p = X[k] + sd * d * n
                W.append(p)
                if float(np.hypot(pts[:, 0] - p[0], pts[:, 1] - p[1]).min()) < 0.10:
                    break
        W = np.array([p for p in W if float(np.hypot(*(p - q))) >= self.AHEAD - 0.02])
        if not len(W):
            return False
        self.walls.append(W)
        self.hist = []
        self.log.append(dict(t=round(t, 2), what='gap_block', q=np.round(q, 2).tolist(), at=np.round(X[k], 2).tolist(), clr=round(float(c[j]), 2), w=round(w, 2), n=len(W)))
        return True

    def apply(self, q, rg, amin, ainc, blind=None):
        """把牆畫進掃描（給規劃器看的那一份）。"""
        old = self.old if self.old and self.t_now - self.t_old <= T_CLR else []
        if not self.walls and not old:
            return rg
        out, n = np.asarray(rg, float).copy(), len(rg)
        b = q[2] + amin + ainc * np.arange(n)
        for c in (np.vstack(old) - np.asarray(q[:2], float)) if old else ():   # 剛撤掉的牆：Nav2 對沒回來的光束不清地圖 ⇒ 補成 FAR（比標記上限 2.5 遠、夠把 3 m 內的舊標記清掉），不然牆會一直留著
            D = float(np.hypot(*c))
            e = (b - math.atan2(c[1], c[0]) + math.pi) % (2 * math.pi) - math.pi
            out[(np.abs(e) <= math.asin(min(1.0, (self.R_W + 0.06) / max(D, 1e-6)))) & ~np.isfinite(out)] = FAR
        for c in (np.vstack(self.walls) - np.asarray(q[:2], float)) if self.walls else ():
            D = float(np.hypot(*c))
            if D < self.R_W + 0.30:                                   # 已經在車腳下：不畫
                continue
            e = (b - math.atan2(c[1], c[0]) + math.pi) % (2 * math.pi) - math.pi
            p = D * np.sin(e)
            h = (np.abs(e) < math.pi / 2) & (np.abs(p) < self.R_W)
            hit = D * np.cos(e[h]) - np.sqrt(self.R_W ** 2 - p[h] ** 2)
            out[h] = np.where(np.isfinite(out[h]), np.minimum(out[h], hit), hit)
        if blind is not None:
            out[blind] = rg[blind]
        return out


def static_pts(q, rg, amin, ainc, peds=(), rmax=3.0, blind=None):
    """掃描裡的靜物點（地圖座標）：拿掉在走的人 0.45 m 內的點、被車上立柱擋住的光束（blind）。"""
    rg = np.asarray(rg, float)
    ok = np.isfinite(rg) & (rg > 0.12) & (rg < rmax)
    if blind is not None:
        ok &= ~np.asarray(blind, bool)
    i = np.nonzero(ok)[0]
    b = q[2] + amin + ainc * i
    X = np.c_[q[0] + rg[i] * np.cos(b), q[1] + rg[i] * np.sin(b)]
    for p in peds:
        X = X[np.hypot(X[:, 0] - p[0], X[:, 1] - p[1]) > 0.45]
    return X
