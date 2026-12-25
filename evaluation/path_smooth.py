#!/usr/bin/env python3
"""全域路徑磨平（12/25；PATH_SMOOTH=σ，單位 m，預設 0＝不用）。
原因：規劃器在 5 cm 的格子上找路，路徑是「直走一段、斜走一段」的折線；車頭方向固定時，車子就跟著左右晃（各種避障做法都約 1.8 s 反轉一次，連不避障也一樣）。
Nav2 自己的平滑（w_smooth 0.3／w_data 0.2）只磨得掉約 6 cm 長的鋸齒，0.3 m 以上的折線原樣留著。
做法：沿弧長做高斯平均（標準差 σ），起點、終點不動。
規則：磨平後離牆、家具、看得到的東西不能比原本近（原本就離 FAR 以上的，只要求 ≥ FAR）；做不到的那一小段退回原路徑。
規劃器、代價圖、GMPC 都不動；只換掉交給控制器的那條線。

往空的地方靠（12/25 晚；PATH_WIDE=1，預設關；做在磨平之後）：任務設定裡車子離牆、家具不到 30 cm 時限速 0.12 m/s，到 70 cm 才回到 0.26（PASS_NEAR_*／PASS_CAP_*）。
規劃器不知道這件事，畫的線常常貼著牆走 ⇒ 完整任務約 85／187 s 的行駛被限速，其中 58 s 旁邊 30 cm 內其實有空間。
做法：在原路線左右 OMAX 內，用動態規劃找「照這個限速規則走起來最快」的線（走的時間＋橫移代價），起點、終點不動，再磨一次。
離障礙的規則更嚴：離最近的東西不到 FAR_W 的地方，挪完不能比原本近；行人「車子走到那裡時會在的位置」也算障礙。"""
import math
import os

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


def smooth_path(P, sig, clr=None, start=None, ahead=None):
    """P：(n,2) 路徑點；sig：高斯標準差 m；clr：clear_fn 的回傳；start：車子現在的位置（給了就從這裡開始，不從格子中心）；
    ahead：行人等一下會在的位置（ahead_pts；給了就連這些點也不准更近）。回 (Q, 用了幾成)。"""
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
    T = [(clr, np.minimum(clr(Q), FAR) - TOL)]
    if ahead is not None:
        f = clear_fn(None, ahead)
        T.append((f, np.minimum(f(Q), float(os.environ.get('PATH_SMOOTH_AHEAD_D', '0.80'))) - TOL))   # 離人（車中心到人的邊）超過這個距離就不必再管
    return _blend(Q, S, T, h)


def _blend(Q, S, T, h):
    """能換成 S 的地方換成 S；離障礙會低於門檻的地方退回 Q（漸變接起來）。T：[(離多遠的函數, 每點門檻)…]。回 (線, 平均換了幾成)。"""
    n = len(Q) - 1
    a, left = np.zeros(n + 1), np.ones(n + 1, bool)
    for al in (1.0, 0.75, 0.5, 0.25):
        m = left.copy()
        for c, need in T:
            m &= c(Q + al * (S - Q)) >= need
        a[m] = al
        left &= ~m
    if a.min() < 1.0:                                                 # 不能換的地方：前後 RB 內取最小、再漸變（漸變後不會大於各點允許的量）
        r = int(round(RB / h))
        E = np.pad(a, 2 * r, mode='edge')
        a = np.array([E[i:i + 2 * r + 1].min() for i in range(r, r + n + 1 + 2 * r)])
        w = np.hanning(2 * r + 3)[1:-1]
        a = np.convolve(a, w / w.sum(), 'valid')
    return Q + a[:, None] * (S - Q), float(a.mean())


CAP = tuple(float(os.environ.get(k, v)) for k, v in (('PASS_NEAR_D', '0.30'), ('PASS_CAP_BLEND', '0.40'), ('PASS_NEAR_V', '0.12'), ('PASS_CAP_TOP', '0.26')))   # 任務的近家具限速（同 door_pass_ctrl.near_v）
R_CAR, FAR_W, OMAX, W_LAT, SIG_O = 0.30, 0.80, float(os.environ.get('PW_OMAX', '0.40')), float(os.environ.get('PW_LAT', '1.0')), float(os.environ.get('PW_SIG', '0.40'))   # 車半徑、不必再離更遠的距離（車中心）、最多挪多少、橫移代價（s/m）、挪完再磨的標準差（m）
PW_MIN, PW_AHEAD = float(os.environ.get('PW_MIN', '0')), float(os.environ.get('PW_AHEAD', '6.0'))   # 前面這麼長一段（m）預估省不到這麼多秒就不挪（免得為了一點點好處左右移動）


def v_cap(d):
    """車中心離牆 d 時的限速（m/s）。"""
    u = np.clip((np.asarray(d) - R_CAR - CAP[0]) / max(CAP[1], 1e-6), 0.0, 1.0)
    return CAP[2] + (CAP[3] - CAP[2]) * u * u * (3.0 - 2.0 * u)


def ahead_pts(G, xy):
    """走動中的人在「車子走到那裡時」會在的位置（算法同 plan_scan），各畫一圈點；沒有人在走 ⇒ None。G：每個人有 x＝[px,py,vx,vy] 與 r（地圖座標）。"""
    from plan_scan import V_MIN, t_meet
    C = []
    for k in G or ():
        p, v = np.asarray(k.x[:2], float), np.asarray(k.x[2:4], float)
        if float(np.hypot(*v)) >= V_MIN:
            C.append(p + v * t_meet(p - np.asarray(xy, float), v) + max(float(k.r), 0.25) * _RING)
    return np.concatenate(C) if C else None


_RING = np.c_[np.cos(np.arange(16) * math.pi / 8), np.sin(np.arange(16) * math.pi / 8)]


def widen_path(Q, clr_map, clr=None):
    """Q：(n,2) 磨平後的線（間距約 STEP）；clr_map：離牆、家具多遠（算限速用）；clr：離所有東西多遠（當限制用，None＝同 clr_map）。回 (線, 最多挪多少 m)。"""
    Q = np.asarray(Q, float)
    clr = clr or clr_map
    sg = np.hypot(*np.diff(Q, axis=0).T)
    n, L = len(Q) - 1, float(sg.sum())
    if n < 10 or L < 0.6:
        return Q, 0.0
    h, m = L / n, int(round(OMAX / STEP))
    if float(v_cap(clr_map(Q)).min()) > CAP[3] - 0.01:                # 整條都離得夠遠：不用挪
        return Q, 0.0
    k = max(int(round(0.25 / h)), 1)                                  # 方向取前後 25 cm 的平均，免得法線亂轉
    A = np.r_[[Q[0]] * k, Q, [Q[-1]] * k]
    T = A[2 * k:] - A[:-2 * k]
    T /= np.maximum(np.hypot(*T.T), 1e-9)[:, None]
    N = np.c_[-T[:, 1], T[:, 0]]
    O = np.arange(-m, m + 1) * STEP
    X = Q[:, None] + O[None, :, None] * N[:, None]
    F = X.reshape(-1, 2)
    v = v_cap(clr_map(F)).reshape(n + 1, -1)
    need = np.minimum(clr(Q), FAR_W) - TOL
    bad = clr(F).reshape(n + 1, -1) < need[:, None]
    bad[:, m] = False
    K, iv = 2 * m + 1, 1.0 / v
    C = np.full((n + 1, 3, K), np.inf)                                # C[i, 哪一種, j]：從前一站走到第 i 站第 j 格要幾秒；三種＝不橫移、往負移一格、往正移一格（一步最多一格＝45°）
    for s, dk in enumerate((0, -1, 1)):
        j1, j0 = slice(max(dk, 0), K + min(dk, 0)), slice(max(-dk, 0), K - max(dk, 0))
        D = X[1:, j1] - X[:-1, j0]
        C[1:, s, j1] = np.hypot(D[..., 0], D[..., 1]) * 0.5 * (iv[1:, j1] + iv[:-1, j0]) + W_LAT * (dk * STEP / h) ** 2 * h
    C += np.where(bad, np.inf, 0.0)[:, None]
    J, B, al = np.full(K + 2, np.inf), np.zeros((n + 1, K), int), np.arange(K)
    J[m + 1] = 0.0
    for i in range(1, n + 1):
        c = C[i] + (J[1:-1], J[2:], J[:-2])
        a = c.argmin(0)
        J[1:-1], B[i] = c[a, al], a
    J = J[1:-1]
    if not np.isfinite(J[m]):
        return Q, 0.0
    j = np.empty(n + 1, int)
    j[n] = m
    for i in range(n, 0, -1):
        j[i - 1] = j[i] - (0, -1, 1)[B[i, j[i]]]
    o = O[j]
    if not np.any(o):
        return Q, 0.0
    kg = int(min(math.ceil(3 * SIG_O / h), n))
    g = np.exp(-0.5 * (np.arange(-kg, kg + 1) * h / SIG_O) ** 2)
    o = _filt(o, kg, g / g.sum())
    R, _ = _blend(Q, Q + o[:, None] * N, [(clr, need)], h)
    if PW_MIN > 0.0:
        i = min(int(round(PW_AHEAD / h)), n)
        if _t_cap(Q[:i + 1], clr_map) - _t_cap(R[:i + 1], clr_map) < PW_MIN:
            return Q, 0.0
    return R, float(np.hypot(*(R - Q).T).max())


def _t_cap(P, clr_map):
    """照限速規則走完這條線要幾秒。"""
    return float((np.hypot(*np.diff(P, axis=0).T) / v_cap(clr_map(0.5 * (P[1:] + P[:-1])))).sum())
