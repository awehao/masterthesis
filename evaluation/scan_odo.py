"""雷射修正里程（12/27 凌晨；離線試做）。輪子里程會慢慢偏，但雷射每 0.1 秒看到的牆和家具沒有動 ⇒ 把這一張掃描對到前面幾張（關鍵影格）的牆面，算出車子真正走了多少。
做法＝點對線 ICP（Censi 2008 的 PL-ICP 式）：起始值用輪子里程走的那一小段，里程本身也當一個弱約束（長走廊沿走廊方向看不出來時靠它）；
走 KF_D 公尺加一張關鍵影格，比對時用最近 KF_N 張合起來的點。行人、門扇這些會動的點靠權重壓掉。
用法：o = ScanOdo(amin, inc)；每張掃描 q = o.step(里程位姿 (x,y,yaw), 距離陣列)。回傳修正後位姿（起點與里程相同）。"""
import math
import os
import numpy as np
from scipy.spatial import cKDTree


def _w(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class ScanOdo:
    KF_D, KF_N, KF_R = 0.30, 4, 1.6          # 每走多遠加一張關鍵影格、比對用幾張、只用多近以內的
    GATE0, GATE1 = 0.15, 0.05                # 對應點距離門檻：第一次、之後（m）
    S_R, S_ROB = 0.015, 0.02                 # 一道雷射的誤差、壓掉不合點的尺度（m）
    S_XY, S_XY0, S_TH, S_TH0 = 0.03, 0.004, 0.02, 0.001   # 里程弱約束：每走 1 m／每轉 1 rad 的標準差＋底數
    R_MAX, IT = 8.0, 10
    OLD = os.environ.get('LASER_OLD', '0') == '1'   # 12/30：優先對到 KF_R 以內最早的 OLD_N 張、走過的地方不再加新的 ⇒ 走回來時接回第一次經過的位置（原本新舊混著用，繞一圈回門邊的偏差收不回來）；關＝原行為
    OLD_N = 8

    def __init__(self, amin, inc, n=360, corr=0.25, skip=()):
        a = amin + inc * np.arange(n); self.c, self.s = np.cos(a), np.sin(a); self.corr = corr
        self.skip = [tuple(map(float, x)) for x in skip]                                      # 不拿來比對的圓（里程座標 x,y,半徑）：門扇掃過的範圍，會動、又大又直，會被當成牆
        self.kf, self.q, self.qo, self.sel, self.tree = [], None, None, None, None; self.stat = {}

    def pts(self, r):
        ok = np.isfinite(r) & (r > 0.12) & (r < self.R_MAX); P = np.c_[r * self.c, r * self.s]; P[~ok] = np.nan
        return P, ok

    def normals(self, P, ok):
        """每道雷射用左右各兩點擬合一小段直線；太散（轉角、不同物體）⇒ 不算。"""
        n = len(P); idx = (np.arange(n)[:, None] + np.arange(-2, 3)) % n; Q = P[idx]                      # n×5×2
        d = np.hypot(*(Q - P[:, None]).transpose(2, 0, 1)); lim = np.maximum(0.12, 0.10 * np.hypot(P[:, 0], P[:, 1]))[:, None]
        m = np.isfinite(d) & (d < lim); k = m.sum(1); Qz = np.where(m[..., None], Q, 0.0); mu = Qz.sum(1) / np.maximum(k, 1)[:, None]
        D = np.where(m[..., None], Q - mu[:, None], 0.0); cxx, cyy, cxy = (D[..., 0] ** 2).sum(1), (D[..., 1] ** 2).sum(1), (D[..., 0] * D[..., 1]).sum(1)
        th = 0.5 * np.arctan2(2 * cxy, cxx - cyy); N = np.c_[-np.sin(th), np.cos(th)]                       # 垂直於長軸
        lmin = 0.5 * (cxx + cyy - np.sqrt((cxx - cyy) ** 2 + 4 * cxy ** 2)) / np.maximum(k, 1); good = ok & (k >= 3) & (np.sqrt(np.maximum(lmin, 0)) < 0.02)
        return N, mu, good

    def add_kf(self, P, ok):
        N, mu, g = self.normals(P, ok); c, s = math.cos(self.q[2]), math.sin(self.q[2]); R = np.array([[c, -s], [s, c]])
        self.kf.append((self.q.copy(), mu[g] @ R.T + self.q[:2], N[g] @ R.T)); self.sel = None

    def refs(self):
        d = np.array([np.hypot(*(k[0][:2] - self.q[:2])) for k in self.kf]); o = np.argsort(d); o = tuple(sorted(int(i) for i in o[:self.KF_N] if d[i] < self.KF_R)) or (len(self.kf) - 1,)
        if self.OLD:
            c_ = np.flatnonzero(d < self.KF_R)[:self.OLD_N]; o = tuple(int(i) for i in c_) if len(c_) >= 2 else o   # 編號小＝早
        if o != self.sel:
            self.sel = o; self.RP = np.vstack([self.kf[i][1] for i in o]); self.RN = np.vstack([self.kf[i][2] for i in o]); self.tree = cKDTree(self.RP)
        return float(d.min())

    def step(self, qo, r):
        qo = np.asarray(qo, float)[:3]; P, ok = self.pts(np.asarray(r, float))
        if self.q is None:
            self.q, self.qo = qo.copy(), qo.copy(); self.add_kf(P, ok); return self.q.copy()
        c, s = math.cos(self.qo[2]), math.sin(self.qo[2]); d = qo - self.qo; m = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], _w(d[2])]); self.qo = qo.copy()
        c, s = math.cos(self.q[2] + m[2]), math.sin(self.q[2] + m[2]); P = np.where(ok[:, None], P, np.nan)   # 目前車頭（只給排除範圍用）
        c0, s0 = math.cos(self.q[2]), math.sin(self.q[2]); q0 = self.q + np.array([c0 * m[0] - s0 * m[1], s0 * m[0] + c0 * m[1], m[2]]); q = q0.copy()
        for x_, y_, r_ in self.skip:
            ok = ok & ~(np.hypot(q0[0] + c * P[:, 0] - s * P[:, 1] - x_, q0[1] + s * P[:, 0] + c * P[:, 1] - y_) < r_)
        dmin = self.refs(); B = P[ok]; L = math.hypot(m[0], m[1])
        W0 = np.diag([1 / (self.S_XY * L + self.S_XY0) ** 2] * 2 + [1 / (self.S_TH * abs(m[2]) + self.S_TH0) ** 2]); nin = 0
        if len(B) > 30:
            for it in range(self.IT):
                c, s = math.cos(q[2]), math.sin(q[2]); X = np.c_[c * B[:, 0] - s * B[:, 1], s * B[:, 0] + c * B[:, 1]]; Y = X + q[:2]
                gate = self.GATE0 if it == 0 else (self.GATE0 + self.GATE1) / 2 if it == 1 else self.GATE1; dd, ii = self.tree.query(Y, distance_upper_bound=gate * 2.0)
                k = np.isfinite(dd); ii = ii[k]; n = self.RN[ii]; e = ((self.RP[ii] - Y[k]) * n).sum(1); g = np.abs(e) < gate; n, e, x = n[g], e[g], X[k][g]
                if len(e) < 25:
                    break
                J = np.c_[n, -n[:, 0] * x[:, 1] + n[:, 1] * x[:, 0]]; w = self.corr / (self.S_R ** 2 * (1 + (e / self.S_ROB) ** 2) ** 2)
                H = (J * w[:, None]).T @ J + W0; dq = np.linalg.solve(H, (J * w[:, None]).T @ e + W0 @ np.array([q0[0] - q[0], q0[1] - q[1], _w(q0[2] - q[2])])); q = q + dq; nin = len(e)
                if it > 1 and abs(dq[0]) < 1e-4 and abs(dq[1]) < 1e-4 and abs(dq[2]) < 5e-5:
                    break
        q[2] = _w(q[2]); self.q = q; self.stat = dict(nin=nin, n=len(B))
        if min(np.hypot(*(k[0][:2] - q[:2])) for k in (self.kf if self.OLD else self.kf[-40:])) > self.KF_D and nin > 40:
            self.add_kf(P, ok)
        return q.copy()
