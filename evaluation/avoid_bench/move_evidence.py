#!/usr/bin/env python3
"""動靜判斷：用雷射「看過是空的」當證據（12/25；預設關）。
問題：車體柱子擋住雷射四個方向，靜止的箱子被切到時可見面會滑動，追蹤器估出速度 ⇒ 會車層去讓不存在的行人
（Gazebo 錄檔：未知箱子有 38–51% 的時間被當成移動）。
做法：記住每個格子「最近一次確定是空的」「最近一次有東西」的時間。真的在走的東西會
  (a) 佔到幾秒內還看過是空的位置（前緣），或 (b) 離開後原位置變成看得到是空的（後緣）。
靜止物的可見面怎麼變，都只會落在「沒看過／本來就有東西」的格子。空的範圍往內縮 0.10 m，容忍定位抖動。
概念同「以佔據格點的自由空間矛盾偵測移動物」（文獻見 文獻對照.md §56）；格點大小、時間窗、門檻為本專題自訂。
用法：E＝Evidence(); E.scan(t, (x, y, yaw), ranges, angle_min, angle_inc)；obs＝E.tag(t, obs) ⇒ 沒有移動證據的非靜態點改成 static。"""
import math
import os

import numpy as np

_f = lambda k, d: float(os.environ.get(k, d))                         # noqa: E731
RES, HALF = 0.05, 6.0                                                 # 格子（m）、以車為中心的半寬（m）
RANGE = _f('MV_RANGE', '5.0')                                         # 用到的最遠距離（m）
PAD = _f('MV_PAD', '0.10')                                            # 表面前保留不算空的距離（m）
ERODE = int(round(_f('MV_ERODE', '0.10') / RES))                      # 空的範圍往內縮（格）
T_MEM, T_MIN = _f('MV_T_MEM', '5.0'), _f('MV_T_MIN', '0.3')           # 往回看多久、至少隔多久（s）
HOLD = _f('MV_HOLD', '1.5')                                           # 有證據後維持多久（s）
NEED = int(_f('MV_NEED', '2'))                                        # 連續幾次掃描有證據才算
GATE = 0.5                                                            # 同一物體的關聯距離（m）


class Evidence:
    def __init__(self):
        self.n = int(round(2 * HALF / RES))
        self.o = None                                                 # 視窗左下角的格子索引（世界格；捲動陣列用）
        self.free = np.full((self.n, self.n), -1e9, np.float32)       # 最近一次「連周圍都空」的時間
        self.hist = []                                                # [(t, 表面點)]：後緣檢查用
        self.trk = []                                                 # [中心, 連續次數, 最後有證據的時間, 最後看到的時間]
        self.t = None

    def _roll(self, q):
        o = (int(math.floor((q[1] - HALF) / RES)), int(math.floor((q[0] - HALF) / RES)))
        if self.o is None:
            self.o = o
            return
        dr, dc = o[0] - self.o[0], o[1] - self.o[1]
        if dr or dc:
            self.free = np.roll(self.free, (-dr, -dc), (0, 1))
            if dr:
                self.free[slice(-dr, None) if dr > 0 else slice(0, -dr)] = -1e9
            if dc:
                self.free[:, slice(-dc, None) if dc > 0 else slice(0, -dc)] = -1e9
            self.o = o

    def _ij(self, P):
        r = np.floor(P[..., 1] / RES).astype(int) - self.o[0]
        c = np.floor(P[..., 0] / RES).astype(int) - self.o[1]
        ok = (r >= 0) & (r < self.n) & (c >= 0) & (c < self.n)
        return r, c, ok

    def scan(self, t, q, rg, amin, ainc):
        """一次掃描：更新「確定是空的」格子。無回波（含盲區）不當成空的。"""
        if self.t is not None and t < self.t - 1e-6:
            self.__init__()
        self.t = t
        self._roll(q)
        rg = np.asarray(rg, float)
        k = np.nonzero(np.isfinite(rg) & (rg > 0.12))[0]
        if not len(k):
            return
        # 每個格子換算到最近的光束：距離小於該光束回波 − PAD ⇒ 空（比逐光束畫線快，遠處也不會有縫）
        if not hasattr(self, '_g'):
            u = (np.arange(self.n) + 0.5) * RES
            self._g = np.meshgrid(u, u)
        X = self._g[0] + self.o[1] * RES - q[0]
        Y = self._g[1] + self.o[0] * RES - q[1]
        D = np.hypot(X, Y)
        a = np.arctan2(Y, X) - q[2] - amin
        i = np.rint((a % (2 * math.pi)) / ainc).astype(int) % len(rg)
        R = np.where(np.isfinite(rg), np.minimum(rg, RANGE + PAD), 0.0)
        R = np.minimum(np.minimum(R, np.roll(R, 1)), np.roll(R, -1))  # 相鄰光束取最近：邊緣不誤判成空
        F = D < R[i] - PAD
        e = ERODE
        if e > 0:                                                     # 往內縮：四周 e 格內都要是空的（可分離的最小值濾波）
            c = np.cumsum(np.pad(F.astype(np.int32), ((0, 0), (e + 1, e))), 1)
            F = (c[:, 2 * e + 1:] - c[:, :-2 * e - 1]) == 2 * e + 1
            c = np.cumsum(np.pad(F.astype(np.int32), ((e + 1, e), (0, 0))), 0)
            F = (c[2 * e + 1:] - c[:-2 * e - 1]) == 2 * e + 1
        self._prev = self.free                                        # 判斷前緣要用「這次掃描之前」的記錄
        self.free = np.where(F, np.float32(t), self.free)

    def tag(self, t, obs, copy=True):
        """非靜態點依位置分群 ⇒ 有移動證據的保留，沒有的改成 static（速度 0）。"""
        if not obs or self.o is None:
            return obs
        idx = [i for i, o in enumerate(obs) if not o.get('static')]
        if not idx:
            return obs
        P = np.array([[float(obs[i]['x']), float(obs[i]['y'])] for i in idx])
        lab = np.arange(len(P))                                       # 0.35 m 內相連＝同一物體
        N = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1]) < 0.35
        for _ in range(len(P)):
            l2 = np.where(N, lab[None], len(P)).min(1)
            if (l2 == lab).all():
                break
            lab = l2
        r, c, ok = self._ij(P)
        tf = np.where(ok, self.free[np.clip(r, 0, self.n - 1), np.clip(c, 0, self.n - 1)], -1e9)
        front = (t - tf < T_MEM) & (t - tf >= 0.0)                    # (a) 現在有東西，幾秒內看過連周圍都是空的
        mov = np.zeros(len(P), bool)
        for g in np.unique(lab):
            m = lab == g
            cen = P[m].mean(0)
            nb = 0                                                    # (b) 後緣：這物體 T_MIN 以前的表面點，之後被看到是空的
            for th, Ph in self.hist:
                if T_MIN <= t - th <= 3.0:
                    Q = Ph[np.hypot(*(Ph - cen).T) < 0.8]
                    if len(Q):
                        r_, c_, ok_ = self._ij(Q)
                        nb = max(nb, int((ok_ & (self.free[np.clip(r_, 0, self.n - 1), np.clip(c_, 0, self.n - 1)] > th + T_MIN)).sum()))
            ev = int(front[m].sum()) >= min(2, int(m.sum())) or nb >= 2
            k = min(self.trk, key=lambda z: float(np.hypot(*(z[0] - cen))), default=None)
            if k is None or float(np.hypot(*(k[0] - cen))) > GATE:
                k = [cen, 0, -9.0, t]
                self.trk.append(k)
            if t > k[3] + 1e-6 or k[1] == 0:
                k[1] = k[1] + 1 if ev else 0
            k[0], k[3] = cen, t
            if k[1] >= NEED:
                k[2] = t
            mov[m] = t - k[2] <= HOLD
        self.trk = [k for k in self.trk if t - k[3] < 1.0]
        if not self.hist or t - self.hist[-1][0] >= 0.25:
            self.hist.append((t, P))
            self.hist = [h for h in self.hist if t - h[0] <= 3.0]
        out = list(obs)
        for i, mv in zip(idx, mov):
            if not mv:
                out[i] = {**obs[i], 'static': True, 'vx': 0.0, 'vy': 0.0}
        return out
