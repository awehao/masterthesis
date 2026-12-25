#!/usr/bin/env python3
"""全域路徑磨平（12/25；PATH_SMOOTH=σ，單位 m，預設 0＝不用）。
原因：規劃器在 5 cm 的格子上找路，路徑是「直走一段、斜走一段」的折線；車頭方向固定時，車子就跟著左右晃（各種避障做法都約 1.8 s 反轉一次，連不避障也一樣）。
Nav2 自己的平滑（w_smooth 0.3／w_data 0.2）只磨得掉約 6 cm 長的鋸齒，0.3 m 以上的折線原樣留著。
做法：沿弧長做高斯平均（標準差 σ），起點、終點不動。
規則：磨平後離牆、家具、看得到的東西不能比原本近（原本就離 FAR 以上的，只要求 ≥ FAR）；做不到的那一小段退回原路徑。
規劃器、代價圖、GMPC 都不動；只換掉交給控制器的那條線。"""
import math

import numpy as np
from scipy.spatial import cKDTree

STEP, FAR, TOL = 0.05, 0.55, 0.01                                     # 取點間距、不必再離更遠的距離（車中心到障礙；車半徑 0.30）、容許誤差（m）
RB = 0.30                                                             # 退回原路徑時，前後多長一段一起漸變（m）


def clear_fn(mp, pts=None):
    """路徑點離障礙多遠（m）：靜態地圖的距離場（yield_side._load_map 的格式）＋最新一筆掃描打到的點。"""
    tree = None if pts is None or not len(pts) else cKDTree(np.asarray(pts, float))

    def f(Q):
        d = np.full(len(Q), 9.0)
        if mp:
            c = ((Q[:, 0] - mp['ox']) / mp['res']).astype(int)
            r = mp['H'] - 1 - ((Q[:, 1] - mp['oy']) / mp['res']).astype(int)
            ok = (r >= 0) & (r < mp['H']) & (c >= 0) & (c < mp['W'])
            d[~ok] = 0.0
            d[ok] = mp['dist'][r[ok], c[ok]]
        if tree is not None:
            d = np.minimum(d, tree.query(Q)[0])
        return d
    return f


def _filt(x, k, g):
    """兩端以端點為中心反向延伸再做加權平均 ⇒ 端點值不變。"""
    E = np.r_[2 * x[0] - x[k:0:-1], x, 2 * x[-1] - x[-2:-k - 2:-1]]
    return np.convolve(E, g, 'valid')


def smooth_path(P, sig, clr=None, start=None):
    """P：(n,2) 路徑點；sig：高斯標準差 m；clr：clear_fn 的回傳；start：車子現在的位置（給了就從這裡開始，不從格子中心）。回 (Q, 用了幾成)。"""
    P = np.asarray(P, float)
    if start is not None and float(np.hypot(*(P[0] - start))) < 0.10:
        P = np.r_[[np.asarray(start, float)], P[1:]]
    d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    if d[-1] < 0.30 or sig <= 0:
        return P, 0.0
    n = max(int(round(d[-1] / STEP)), 4)
    u = np.linspace(0.0, d[-1], n + 1)
    Q = np.c_[np.interp(u, d, P[:, 0]), np.interp(u, d, P[:, 1])]
    h = d[-1] / n
    k = int(min(math.ceil(3 * sig / h), n))
    g = np.exp(-0.5 * (np.arange(-k, k + 1) * h / sig) ** 2)
    g /= g.sum()
    S = np.c_[_filt(Q[:, 0], k, g), _filt(Q[:, 1], k, g)]
    if clr is None:
        return S, 1.0
    need = np.minimum(clr(Q), FAR) - TOL
    a, left = np.zeros(n + 1), np.ones(n + 1, bool)
    for al in (1.0, 0.75, 0.5, 0.25):
        m = left & (clr(Q + al * (S - Q)) >= need)
        a[m] = al
        left &= ~m
    if a.min() < 1.0:                                                 # 不能磨的地方：前後 RB 內取最小、再漸變（漸變後不會大於各點允許的量）
        r = int(round(RB / h))
        E = np.pad(a, 2 * r, mode='edge')
        a = np.array([E[i:i + 2 * r + 1].min() for i in range(r, r + n + 1 + 2 * r)])
        w = np.hanning(2 * r + 3)[1:-1]
        a = np.convolve(a, w / w.sum(), 'valid')
    return Q + a[:, None] * (S - Q), float(a.mean())
