#!/usr/bin/env python3
"""會車層的幾種替代做法（12/25 Howard「作幾個避障看哪個最好、最適配整體架構」；預設關，YS_METHOD 沒設＝原會車層）。
接口和 yield_side 相同：GMPC 求解前改導航參考視窗；GMPC、CBF、Shield 不動。

共同部分（四種做法一樣，才比得出原理差別）：
  行人：每群一個等速卡爾曼濾波（原做法是 1 s 位移差；換選擇的時刻方向誤差 p95 約 70°）。
  觸發：照名目速度走真實路徑，T 秒內離某位行人不到需求距離才介入；清空一段時間後平順交回。
  代價（單位＝秒）：晚到多少＋偏離路徑＋左右移動＋靠近行人的機率代價（預測越遠越不確定 ⇒ 門檻越寬）＋牆／未知物。
  輸出：自己積分的連續參考（速度一階平滑）⇒ 換計畫時參考位置不跳。
做法：
  vo    速度障礙法（Fiorini & Shiller 1998）：直接挑一個 T 秒內不會撞、又最接近想要的速度。
  mppi  取樣（Williams 等 2017 的路徑積分）：幾百條隨機走法依代價加權平均，上次結果當起點。
  dp    路徑座標（沿路 s、左右 l）＋時間的格點動態規劃，取單一最佳；偏離上次計畫要付代價。
  topo  先分走法（對每位衝突行人從左過／從右過，含等待），每種各解一次 dp，再選；上次走法的代價乘 0.75（概念取自 T-MPC，de Groot 等 T-RO 2024）。"""
import math
import os

import numpy as np

import yield_side as YS

METHOD = os.environ.get('YS_METHOD', '')
_f = lambda k, d: float(os.environ.get(k, d))                         # noqa: E731
T_H, DTP = _f('YT_T', '8.0'), 0.5                                     # 前瞻（s）、時間格（s）
DL, L_MAX = 0.05, _f('YT_LMAX', '1.3')                                # 左右格、最大偏移（m）
VMAX = _f('YT_VMAX', '0.26')
NEED0 = YS.R_BASE + _f('YT_PAD', '0.25')                              # 中心距需求＝車 0.30＋餘裕 0.25＋行人半徑
SIG0, SIGV = _f('YT_SIG0', '0.05'), _f('YT_SIGV', '0.03')             # 位置不確定：近處（m）、隨時間增加（m/s）
W_L, W_DL, W_HARD, W_CONS = _f('YT_W_L', '0.15'), _f('YT_W_DL', '0.4'), _f('YT_W_HARD', '6.0'), _f('YT_W_CONS', '0.3')
KEEP = _f('YT_KEEP', '0.75')                                          # topo：上次走法的代價乘這個
KEEP0 = _f('YT_KEEP0', '0.3')                                         # topo：另外再減（s），代價很小時也有遲滯
PLAN_DT, TAU_V = _f('YT_PLAN_DT', '0.25'), _f('YT_TAU_V', '0.35')     # 重算週期、輸出速度平滑（s）
OVER = _f('YT_OVER', '1.08')                                          # dp 一步的合成速度容許倍率（1＝原來，不准全速側移）
BACK = _f('YT_BACK', '0')                                             # >0：允許沿路徑往後退讓（半速），每秒多付這麼多代價（0＝不退）
BKN, BKF = _f('YT_BKN', '8'), _f('YT_BKF', '0')                      # 12/31（擁擠的家：兩位行人並排走來，車夾在中間）：身後最多退幾格（一格＝0.065 m；8＝原本 0.52 m）、1＝准許全速退（0＝原本只准半速）
TRIG = _f('YT_TRIG', '0.2')                                           # 衝突越遠要連續看到越久才介入：(t1−2)×TRIG 秒，上限 0.8
CLEAR_S, REL_S = _f('YT_CLEAR_S', '0.6'), _f('YT_REL_S', '0.8')       # 連續安全這麼久才交回、交回時的過渡時間
KF_Q, KF_R, KF_MIN_AGE = _f('YT_KF_Q', '0.02'), _f('YT_KF_R', '0.10'), _f('YT_KF_MIN_AGE', '0.8')
V_MIN, SEE_R = _f('YT_V_MIN', '0.06'), _f('YT_SEE_R', '4.5')
KF_TURN = _f('YT_KF_TURN', '0.03')                                    # 折返偵測：量測連續偏離預測 ⇒ 速度變異數加回這麼多（0＝關）
NET_V, NET_CONS = _f('YT_NET_V', '0.08'), _f('YT_NET_CONS', '0.6')   # 假行人過濾：近 2 s 真的有沿估計方向移動才算（未知箱子可見面變化會像在動）
MPPI_K, MPPI_LAM = int(_f('YT_MPPI_K', '300')), _f('YT_MPPI_LAM', '0.4')
REV, REV_T = _f('YT_REV', '0'), _f('YT_REV_T', '1.0')                  # 12/31：行人也可能折返 ⇒ 另外加「現在折返」這個可能的代價（權重；0＝不加，原行為）、折返前停幾秒
REL_PASS, REL_MISS = _f('YT_REL_PASS', '0'), _f('YT_REL_MISS', '0.9')      # 01/01：>0：行人這麼多秒內會走到（車不動的話最近離 REL_MISS 以內）⇒ 先不交回導航；0＝原行為
FUT = None                                                            # 只給離線測試台：回行人真正的未來位置（量上限用）；None＝等速外推
M = int(round(T_H / DTP))
TG = DTP * np.arange(M + 1)
SIG = np.sqrt(SIG0 ** 2 + (SIGV * TG) ** 2)


def _fut(k):
    """行人接下來每格時間的位置（M+1, 2）：等速外推。"""
    return k.x[:2] + np.outer(TG, k.x[2:]) if FUT is None else FUT(k)


def configure(**kw):
    """（對照台調參用）改模組常數並重算衍生值；PAD＝中心距餘裕。"""
    global NEED0, M, TG, SIG
    g = globals()
    for k, v in kw.items():
        if k == 'PAD':
            NEED0 = YS.R_BASE + v
        else:
            assert k in g, k
            g[k] = type(g[k])(v)
    M = int(round(T_H / DTP))
    TG = DTP * np.arange(M + 1)
    SIG = np.sqrt(SIG0 ** 2 + (SIGV * TG) ** 2)


# ---------------------------------------------------------------- 行人追蹤
class _Trk:
    """等速卡爾曼：x＝[px, py, vx, vy]；r＝半徑估計（長形物體會大於 R_MIN）。"""
    _id = 0

    def __init__(self, m, t, v0, r):
        _Trk._id += 1
        self.id, self.t0, self.t, self.r, self.z, self.e, self.h = _Trk._id, t, t, r, None, 0.0, [(t, *m)]
        self.x = np.r_[m, np.clip(v0, -0.4, 0.4)]
        self.P = np.diag([KF_R ** 2, KF_R ** 2, 0.04, 0.04])

    def predict(self, t):
        d = max(0.0, t - self.t)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = d
        Q = np.zeros((4, 4))
        for a in (0, 1):
            Q[a, a], Q[a, a + 2], Q[a + 2, a], Q[a + 2, a + 2] = KF_Q * d ** 3 / 3, KF_Q * d * d / 2, KF_Q * d * d / 2, KF_Q * d
        self.x, self.P, self.t = F @ self.x, F @ self.P @ F.T + Q, t

    def update(self, z):
        S = self.P[:2, :2] + np.eye(2) * KF_R ** 2
        Si, y = np.linalg.inv(S), z - self.x[:2]
        self.e += 0.35 * (float(y @ Si @ y) - self.e)                 # 正規化新息的移動平均（正常約 2）
        if KF_TURN > 0 and self.e > 3.5:
            self.P[2, 2] += KF_TURN
            self.P[3, 3] += KF_TURN
        Kg = self.P[:, :2] @ Si
        self.x = self.x + Kg @ y
        self.P = self.P - Kg @ self.P[:2, :]
        self.h.append((self.t, *z))
        while self.t - self.h[0][0] > 2.0:
            self.h.pop(0)

    def moving(self):
        """近 2 s 的淨位移：夠快、而且方向和估計速度一致。"""
        T = self.t - self.h[0][0]
        if T < 0.6:
            return True
        v = self.x[2:]
        s = max(float(np.linalg.norm(v)), 1e-6)
        n = max(1, len(self.h) // 5)                                  # 頭尾各取平均，壓雜訊
        a, b = np.mean([k[1:] for k in self.h[:n]], 0), np.mean([k[1:] for k in self.h[-n:]], 0)
        T *= 1.0 - n / max(len(self.h), 1)
        d = (b - a) / max(T, 0.3)
        return float(np.linalg.norm(d)) >= NET_V and float(d @ v) / s >= NET_CONS * s or self.e > 3.5


def _center(P, q):
    """看到的是近側表面點：中心＝平均點沿視線往後推一個半徑，再用「每點離中心都是 R」修正兩步（2 點以上）。"""
    m = P.mean(0)
    d = m - q
    c = m + YS.R_MIN * d / max(float(np.linalg.norm(d)), 1e-6)
    c0 = c.copy()
    if len(P) >= 2:
        for _ in range(2):
            e = c - P
            n = np.maximum(np.linalg.norm(e, axis=1), 1e-6)
            J = e / n[:, None]
            A = J.T @ J + 0.3 * np.eye(2)
            c = c - np.linalg.solve(A, J.T @ (n - YS.R_MIN) + 0.3 * (c - c0))
    return c


class Peds:
    def __init__(self):
        self.trk, self.G = [], []

    def step(self, t, q, obs):
        Z = []
        for g in YS._groups(obs):
            if YS.GHOST_CLR > 0 and np.median(_clear_grid(g['P'])) < YS.GHOST_CLR:   # 貼著地圖牆／家具的「移動群」＝靜物假移動
                continue
            c = _center(g['P'], q)
            Z.append((c, g['v'], float(np.clip(np.max(np.linalg.norm(g['P'] - c, axis=1)), YS.R_MIN, 0.85)), g['P'].mean(0)))
        for k in self.trk:
            k.predict(t)
        used = set()
        for c, v, r, raw in Z:
            j = min((i for i in range(len(self.trk)) if i not in used), key=lambda i: float(np.linalg.norm(self.trk[i].x[:2] - c)), default=None)
            if j is not None and np.linalg.norm(self.trk[j].x[:2] - c) < 0.7:
                k = self.trk[j]
                if k.z is None or not np.array_equal(k.z, raw):       # 感測 10 Hz、控制 20 Hz：同一筆量測不重複更新
                    k.update(c)
                    k.r += 0.1 * (r - k.r)
                used.add(j)
            else:
                k = _Trk(c, t, v, r)
                self.trk.append(k)
                used.add(len(self.trk) - 1)
            k.seen, k.z = t, raw
        self.trk = [k for k in self.trk if t - k.seen < 1.0]
        self.G = [k for k in self.trk if t - k.t0 >= KF_MIN_AGE and np.linalg.norm(k.x[2:]) >= V_MIN and np.linalg.norm(k.x[:2] - q) < SEE_R and k.moving()]


# ---------------------------------------------------------------- 路徑與地圖
def _clear_grid(P):
    """P（…,2）離地圖障礙的距離（向量化；同 yield_side.clearance）。沒有地圖 ⇒ 無限大。"""
    m = YS._load_map()
    if not m:
        return np.full(P.shape[:-1], np.inf)
    c = np.floor((P[..., 0] - m['ox']) / m['res']).astype(int)
    r = m['H'] - 1 - np.floor((P[..., 1] - m['oy']) / m['res']).astype(int)
    ok = (r >= 0) & (r < m['H']) & (c >= 0) & (c < m['W'])
    out = np.zeros(P.shape[:-1])
    out[ok] = np.asarray(m['dist'])[r[ok], c[ok]]
    return out


def _resample(path, q, n, ds, extend):
    """路徑自 q 的投影點起每 ds 取一點（n 點）；回 (點, 法向, q 的左右偏移)。extend：不夠長時沿最後方向延伸，否則停在終點。"""
    A, d = path[:-1], np.diff(path, axis=0)
    ln = np.linalg.norm(d, axis=1)
    k = ln > 1e-6
    A, d, ln = A[k], d[k], ln[k]
    if not len(ln):
        return np.repeat(path[:1], n, 0), np.repeat([[0.0, 1.0]], n, 0), 0.0
    u = np.clip(((q - A) * d).sum(1) / ln ** 2, 0.0, 1.0)
    i = int(np.argmin(((A + u[:, None] * d - q) ** 2).sum(1)))
    cum = np.r_[0.0, np.cumsum(ln)]
    s = float(cum[i] + u[i] * ln[i]) + ds * np.arange(n)
    V = np.vstack([A, A[-1:] + d[-1:]])
    P = np.c_[np.interp(s, cum, V[:, 0]), np.interp(s, cum, V[:, 1])]
    e = d[-1] / ln[-1]
    ov = np.maximum(s - cum[-1], 0.0)
    if extend:
        P = P + ov[:, None] * e
    w = max(1, int(round(0.20 / max(ds, 1e-3))))                      # 切向用 ±0.2 m 弦（格點路徑的折角不直接進法向）
    j = np.arange(n)
    T = P[np.minimum(j + w, n - 1)] - P[np.maximum(j - w, 0)]
    nt = np.linalg.norm(T, axis=1)
    T = np.where(nt[:, None] > 1e-6, T / np.maximum(nt, 1e-9)[:, None], e)
    N = np.c_[-T[:, 1], T[:, 0]]
    return P, N, float((q - P[0]) @ N[0])


# ---------------------------------------------------------------- 共同代價
def _ped_cost(D, need, sig):
    """D：中心距；每格時間的代價（s）＝W_HARD×(侵入機率＋4×侵入深度)。"""
    z = (need - D) / sig
    return DTP * W_HARD * (1.0 / (1.0 + np.exp(np.clip(-1.7 * z, -40, 40))) + 4.0 * np.maximum(need - D, 0.0))


class Ctx:
    """一次規劃的輸入（四種做法共用）。"""
    def __init__(self, t, q, v, path, extend, vn, G, stat, prev, manip):
        self.t, self.q, self.v, self.vn, self.G, self.stat, self.prev, self.manip = t, q, v, vn, G, stat, prev, manip
        self.ds = 0.5 * vn * DTP                                      # 速度三檔：0、半速、名目
        self.P, self.N, self.l0 = _resample(path, q, 2 * M + 1, self.ds, extend)
        self.i0 = 0                                                   # 目前位置在沿路格的索引（前面的格＝身後）
        if BACK > 0 and not manip:
            self.i0 = int(BKN)                                        # 身後用直線（路徑只從車子現在的位置開始）
            T0 = np.array([self.N[0, 1], -self.N[0, 0]])
            self.P = np.vstack([self.P[0] - np.outer(self.ds * np.arange(self.i0, 0, -1), T0), self.P])
            self.N = np.vstack([np.repeat(self.N[:1], self.i0, 0), self.N])

    def ped(self, k, j):
        return self.P0[k] + self.V0[k] * TG[j]

    def lattice(self):
        nL = 0 if self.manip else int(round(L_MAX / DL))
        self.l = DL * np.arange(-nL, nL + 1)
        self.W = self.P[:, None, :] + self.l[None, :, None] * self.N[:, None, :]
        cl = _clear_grid(self.W)
        nS = len(self.P)
        near = (np.abs(self.l) <= 0.026)[None, :] | ((np.abs(self.l - self.l0) <= 0.051)[None, :] & (np.abs(np.arange(nS) - self.i0) < 6)[:, None])   # 名目路徑本身與目前位置附近照導航
        c = np.repeat(W_L * DTP * np.abs(self.l)[None, :], nS, 0)
        c = c + DTP * 1.5 * np.clip((0.55 - cl) / 0.15, 0.0, 1.0)     # 離牆 0.55 m 內漸增（CBF 對牆的邊界在 0.43 m，參考不要去頂它）
        c[(cl < YS.R_BASE + YS.WALL_PAD) & ~near] = 1e3
        if len(self.stat):
            d = np.sqrt(((self.W[:, :, None, :] - self.stat[None, None]) ** 2).sum(3)).min(2)
            c[(d < YS.R_BASE + 0.12) & ~near] = 1e3
        self.node = c
        self.m0 = int(np.clip(round(self.l0 / DL) + nL, 0, 2 * nL))
        E = np.repeat(c[None], M + 1, 0)
        for k in self.G:
            C = _fut(k)
            D = np.sqrt(((self.W[None] - C[:, None, None, :]) ** 2).sum(3))
            E += _ped_cost(D, NEED0 + k.r, SIG[:, None, None])
            if REV > 0:                                               # 他也可能現在就折返（權重 REV）：先停 REV_T 秒再往回走
                C = k.x[:2] - np.outer(np.maximum(TG - REV_T, 0.0), k.x[2:])
                D = np.sqrt(((self.W[None] - C[:, None, None, :]) ** 2).sum(3))
                E += REV * _ped_cost(D, NEED0 + k.r, SIG[:, None, None])
        self.E = E
        return self


def _dp(ctx, E):
    """E：(類別 C, 時間 M+1, 沿路, 左右) 的格點代價；回每類 (總代價, 沿路索引, 左右索引)。"""
    nC, _, nS, nM = E.shape
    ds = ctx.ds
    # 可用的一步：合成速度不超過上限；「全速前進＋偏一格」超過約 7% ⇒ 准走、超出的部分折算成時間（否則側移一定要先降到半速，側移代價被高估約 3.6 倍）
    mv = [(a, b) for a in ((2, 1, 0, -1, -2) if ctx.i0 and BKF > 0 else (2, 1, 0, -1) if ctx.i0 else (2, 1, 0)) for b in (0, -1, 1, -2, 2) if math.hypot(a * ds, b * DL) <= OVER * VMAX * DTP + 1e-6 and abs(b) < nM]
    tx = [max(math.hypot(a * ds, b * DL) / VMAX - DTP, 0.0) for a, b in mv]
    C = np.full((nC, nS, nM), np.inf)
    C[:, ctx.i0, ctx.m0] = 0.0
    bk = np.zeros((M + 1, nC, nS, nM), np.int8)
    pad = np.full((nC, nS + 4, nM + 4), np.inf)
    for j in range(1, M + 1):
        pad[:, 2:2 + nS, 2:-2] = C
        best = pad[:, 2 - mv[0][0]:2 - mv[0][0] + nS, 2:2 + nM] + (1.0 - 0.5 * mv[0][0]) * DTP
        b_ = bk[j]
        for i, (a, b) in enumerate(mv[1:], 1):
            c = pad[:, 2 - a:2 - a + nS, 2 - b:2 - b + nM] + ((1.0 - 0.5 * a) * DTP + W_DL * abs(b) * DL + tx[i] + (BACK * DTP if a < 0 else 0.0))
            u = c < best
            np.copyto(best, c, where=u)
            b_[u] = i
        C = best + E[:, j]
    C = C + 0.3 * np.abs(ctx.l)[None, None, :]
    out = []
    for k in range(nC):
        i, m = np.unravel_index(int(np.argmin(C[k])), (nS, nM))
        J, S, L = float(C[k, i, m]), [i], [m]
        for j in range(M, 0, -1):
            a, b = mv[bk[j, k, i, m]]
            i, m = i - a, m - b
            S.append(i)
            L.append(m)
        out.append((J, np.array(S[::-1]), np.array(L[::-1])))
    return out


def _world(ctx, S, L):
    W = ctx.W[S, L]
    return W + (ctx.q - W[0])[None] * np.exp(-TG / 1.0)[:, None]      # 起點接到車子實際位置


def _dev(ctx):
    """偏離上次計畫的代價（世界座標、時間對齊後投影到目前的路徑座標）。"""
    if ctx.prev is None:
        return 0.0
    tt = ctx.t + TG - ctx.prev['t0']
    Wp = np.c_[np.interp(tt, TG, ctx.prev['W'][:, 0]), np.interp(tt, TG, ctx.prev['W'][:, 1])]
    i = np.argmin(((Wp[:, None] - ctx.P[None]) ** 2).sum(2), axis=1)
    lp = ((Wp - ctx.P[i]) * ctx.N[i]).sum(1)
    nS = len(ctx.P)
    return W_CONS * DTP * (np.minimum(np.abs(ctx.l[None] - lp[:, None]), 1.0)[:, None, :] + 0.5 * np.minimum(np.abs(np.arange(nS)[None] - i[:, None]) * ctx.ds, 1.0)[:, :, None])


def _label(ctx, W):
    """走法的說明標籤：左／右／等／照走（以最大偏移與前進比例判斷）。"""
    d = W - ctx.P[np.argmin(((W[:, None] - ctx.P[None]) ** 2).sum(2), axis=1)]
    l = (d * ctx.N[np.argmin(((W[:, None] - ctx.P[None]) ** 2).sum(2), axis=1)]).sum(1)
    k = int(np.argmax(np.abs(l)))
    adv = float(np.linalg.norm(np.diff(W, axis=0), axis=1).sum()) / max(ctx.vn * T_H, 1e-6)
    return ('L' if l[k] > 0.15 else 'R' if l[k] < -0.15 else ('S' if adv < 0.85 else 'N')), round(float(l[k]), 2)


# ---------------------------------------------------------------- 各做法：plan(ctx) → (W, 走法鍵, 資訊)
class DP:
    def plan(self, ctx):
        ctx.lattice()
        J, S, L = _dp(ctx, (ctx.E + _dev(ctx))[None])[0]
        W = _world(ctx, S, L)
        return W, _label(ctx, W)[0], dict(J=round(J, 2))


class Topo:
    def __init__(self):
        self.sig = {}

    @staticmethod
    def _sides(W, cf):
        """每位行人：走法相對於他轉過的角度（逆時針為正）；轉不到 60° ＝ 這段時間還沒經過他。"""
        g = {}
        for k in cf:
            r = W - _fut(k)
            a = np.unwrap(np.arctan2(r[:, 1], r[:, 0]))
            if abs(a[-1] - a[0]) > math.radians(60):
                g[k.id] = 1 if a[-1] > a[0] else -1
        return g

    def plan(self, ctx):
        ctx.lattice()
        nom = ctx.P[np.minimum(ctx.i0 + 2 * np.arange(M + 1), len(ctx.P) - 1)]
        cf = []
        for k in ctx.G:                                               # 會衝突的行人：依最接近時刻取前兩位
            d = np.linalg.norm(nom - _fut(k), axis=1)
            if d.min() < NEED0 + k.r + 0.35 or k.id in self.sig:
                cf.append((int(np.argmin(d)), k))
        cf = [k for _, k in sorted(cf, key=lambda x: x[0])][:2]
        sigs, E = [{}], [ctx.E]
        for k in cf:
            r0 = ctx.q - k.x[:2]
            u0 = r0 / max(float(np.linalg.norm(r0)), 1e-6)
            n0 = np.array([-u0[1], u0[0]])
            R = ctx.W[None] - _fut(k)[:, None, None, :]
            band, side = np.abs(R @ u0) < 0.14, R @ n0
            blk = [np.where(band & (side * s > 0), 1e3, 0.0) for s in (1, -1)]   # 擋住這一側 ⇒ 只能從另一側過
            sigs = [{**g, k.id: -s} for g in sigs for s in (1, -1)]
            E = [e + b for e in E for b in blk]
        R = _dp(ctx, np.array(E) + _dev(ctx))
        best = None
        for g, (J, S, L) in zip(sigs, R):
            g = self._sides(ctx.W[S, L], cf)                          # 以這條走法實際從哪側過為準；還沒經過的不算
            same = any(i in self.sig for i in g) and all(self.sig.get(i, s) == s for i, s in g.items())
            Je = J * KEEP - KEEP0 if same and J < 500 else J
            if best is None or Je < best[0]:
                best = (Je, J, g, S, L)
        _, J, g, S, L = best
        self.sig = {**{i: s for i, s in self.sig.items() if any(k.id == i for k in cf)}, **g}   # 走法暫時沒經過（例如先等）⇒ 保留原本選的邊
        W = _world(ctx, S, L)
        return W, (','.join(f'{i}{"+" if s > 0 else "-"}' for i, s in sorted(self.sig.items())) or 'N'), dict(J=round(J, 2), Js=[round(r[0], 1) for r in R], d=_label(ctx, W)[0])


class VO:
    """速度障礙法：候選＝4 檔速度 × 24 方向＋想要的速度＋上次的速度；代價＝離想要的速度多遠＋快撞上的程度＋離上次速度多遠。"""
    def __init__(self):
        self.vp = None

    def plan(self, ctx):
        tgt = ctx.P[min(ctx.i0 + int(round(1.0 / max(ctx.ds, 1e-3))), len(ctx.P) - 1)] - ctx.q   # 往路徑前方 1 m 的點走
        vp = ctx.vn * tgt / max(float(np.linalg.norm(tgt)), 1e-6)
        a = np.arange(24) * (2 * math.pi / 24) + math.atan2(vp[1], vp[0])
        U = np.c_[np.cos(a), np.sin(a)]
        if ctx.manip:                                                 # 抓取／操作中：只可沿路減速
            C = vp * np.array([1.0, 0.0, 0.25, 0.5, 0.75])[:, None]
        else:
            C = np.vstack([[vp], [[0.0, 0.0]], *(s * VMAX * U for s in (0.35, 0.65, 1.0))] + ([] if self.vp is None else [self.vp[None]]))
        cost = np.linalg.norm(C - vp, axis=1) / ctx.vn
        for k in ctx.G:
            p, w, R = k.x[:2] - ctx.q, C - k.x[2:], NEED0 + k.r       # 相對速度 w：何時進到需求距離
            d2 = float(p @ p)
            b, vv = w @ p, np.maximum((w ** 2).sum(1), 1e-9)
            if d2 <= R * R:                                           # 已在需求距離內：靠近的方向罰、離開的方向不罰
                cost += 4.0 * np.maximum(b, 0.0) / (math.sqrt(d2) * 0.26) + 2.0 * (math.sqrt(d2) - R) / -R
                continue
            disc = b * b - vv * (d2 - R * R)
            tc = np.where((disc > 0) & (b > 0), (b - np.sqrt(np.maximum(disc, 0.0))) / vv, np.inf)
            cost += np.where(tc < T_H, 6.0 * (1.0 - tc / T_H) + 1.5, 0.0)
        X = ctx.q + C[:, None, :] * np.array([0.6, 1.2, 2.0])[None, :, None]
        cl = _clear_grid(X)
        c0 = float(_clear_grid(ctx.q[None])[0])
        cost += 50.0 * (cl.min(1) < min(YS.R_BASE + YS.WALL_PAD, c0 - 0.02))
        if len(ctx.stat):
            ds_ = np.linalg.norm(X[:, :, None] - ctx.stat[None, None], axis=3).min((1, 2))
            cost += 50.0 * (ds_ < min(YS.R_BASE + 0.12, float(np.linalg.norm(ctx.stat - ctx.q, axis=1).min()) - 0.02))
        if self.vp is not None:
            cost += 0.5 * np.linalg.norm(C - self.vp, axis=1) / ctx.vn
        v = C[int(np.argmin(cost))]
        self.vp = v
        W = ctx.q + np.outer(TG, v)
        ang = math.degrees(math.atan2(vp[0] * v[1] - vp[1] * v[0], float(vp @ v)))
        return W, ('S' if np.linalg.norm(v) < 0.05 else 'N' if abs(ang) < 12 else 'L' if ang > 0 else 'R'), dict(J=round(float(cost.min()), 2))


class MPPI:
    """在路徑座標取樣（前進比例、左右速度），代價同 dp；重複兩輪，上次結果平移當起點。"""
    def __init__(self):
        self.r = np.random.default_rng(0)
        self.U = None

    def plan(self, ctx):
        nS = len(ctx.P)
        if self.U is None or ctx.prev is None:
            self.U = np.c_[np.ones(M), np.zeros(M)]
        else:
            k = int(round((ctx.t - self.t) / DTP)) if ctx.t - self.t > 0.45 else 0
            if k:
                self.U = np.vstack([self.U[k:], np.repeat(self.U[-1:], k, 0)])[:M]
        if not hasattr(self, 't') or ctx.t - getattr(self, 't', -9) > 0.45:
            self.t = ctx.t
        for _ in range(2):
            e = self.r.normal(0, 1, (MPPI_K, M, 2))
            for j in range(1, M):                                     # 時間相關的擾動
                e[:, j] = 0.8 * e[:, j - 1] + 0.6 * e[:, j]
            Z = self.U[None] + e * (0.35, 0.09)
            Z[0] = self.U
            Z[1] = (1.0, 0.0)
            f, w = np.clip(Z[:, :, 0], -0.5 if ctx.i0 else 0.0, 1.0), np.clip(Z[:, :, 1], -0.2, 0.2)
            sc = np.minimum(1.0, VMAX / np.maximum(np.hypot(f * ctx.vn, w), 1e-6))
            f, w = f * sc, w * sc
            if ctx.manip:
                w = w * 0.0
            s = np.maximum(ctx.i0 + np.cumsum(f, 1) * 2.0, 0.0)
            l = np.clip(ctx.l0 + np.cumsum(w, 1) * DTP, -L_MAX, L_MAX)
            i = np.minimum(s.astype(int), nS - 2)
            fr = (np.minimum(s, nS - 1) - i)[:, :, None]
            X = ctx.P[i] * (1 - fr) + ctx.P[i + 1] * fr + l[:, :, None] * ctx.N[i]
            c = DTP * (1.0 - f + 2.0 * BACK * np.maximum(-f, 0.0)).sum(1) + W_L * DTP * np.abs(l).sum(1) + W_DL * DTP * np.abs(w).sum(1) + 0.3 * np.abs(l[:, -1]) + 0.05 * (np.diff(w, axis=1) ** 2).sum(1) / 0.01
            cl = _clear_grid(X)
            c += (DTP * 1.5 * np.clip((0.55 - cl) / 0.15, 0.0, 1.0) + 20.0 * ((cl < YS.R_BASE + YS.WALL_PAD) & (np.abs(l) > 0.05))).sum(1)
            if len(ctx.stat):
                c += 20.0 * ((np.sqrt(((X[:, :, None] - ctx.stat[None, None]) ** 2).sum(3)).min(2) < YS.R_BASE + 0.12) & (np.abs(l) > 0.05)).sum(1)
            for k in ctx.G:
                D = np.sqrt(((X - (k.x[:2] + np.outer(TG[1:], k.x[2:]))[None]) ** 2).sum(2))
                c += _ped_cost(D, NEED0 + k.r, SIG[None, 1:]).sum(1)
            g = np.exp(-(c - c.min()) / MPPI_LAM)
            g /= g.sum()
            self.U = np.c_[g @ f, g @ w]
        s, l = np.maximum(ctx.i0 + np.r_[0, np.cumsum(self.U[:, 0]) * 2.0], 0.0), np.r_[ctx.l0, np.clip(ctx.l0 + np.cumsum(self.U[:, 1]) * DTP, -L_MAX, L_MAX)]
        i = np.minimum(s.astype(int), nS - 2)
        fr = (np.minimum(s, nS - 1) - i)[:, None]
        W = ctx.P[i] * (1 - fr) + ctx.P[i + 1] * fr + l[:, None] * ctx.N[i]
        W = W + (ctx.q - W[0])[None] * np.exp(-TG / 1.0)[:, None]
        return W, _label(ctx, W)[0], dict(J=round(float(c.min()), 2))


# ---------------------------------------------------------------- 會車層
class Layer:
    def __init__(self, kind='topo'):
        self.kind, self.PL = kind, dict(dp=DP, topo=Topo, vo=VO, mppi=MPPI)[kind]
        self.peds, self.log, self.pl = Peds(), [], None
        self.plan, self.key, self.active, self.t_plan, self.t_clear, self.t_conf = None, None, False, -9.0, None, None
        self.p, self.v, self.rel, self.ref_dt, self.manip = None, np.zeros(2), None, 0.05, False
        self.lock = self.along = self.pchoice = self.cross = None     # 與 yield_side.YieldSide 同名欄位（門區重設用）
        self.off = self.p_off = 0.0

    @property
    def trk(self):
        return self.peds.trk

    def _track(self, t, q, obs):
        self.peds.step(t, q, obs)

    def reset(self):
        self.plan, self.key, self.active, self.t_clear, self.t_conf, self.p, self.rel, self.pl = None, None, False, None, None, None, None, None

    def _nominal(self, q, path, ext, vn):
        """照名目速度走路徑：回（是否安全, 最早衝突時刻）。"""
        P, _, _ = _resample(path, q, M + 1, vn * DTP, ext)
        t1 = 99.0
        for k in self.peds.G:
            d = np.linalg.norm(P - _fut(k), axis=1)
            j = np.nonzero(d < NEED0 + k.r + (0.05 if self.active else 0.0))[0]
            if len(j):
                t1 = min(t1, float(TG[j[0]]))
        return t1 > 90.0, t1

    def _coming(self, q):
        """車停在原地的話，REL_PASS 秒內有沒有行人會走到 REL_MISS 以內。"""
        for k in self.peds.G:
            r, v = k.x[:2] - q, k.x[2:]
            s2 = float(v @ v)
            if s2 < V_MIN ** 2:
                continue
            a = -float(r @ v) / s2
            if 0.0 < a < REL_PASS and float(np.linalg.norm(r + v * a)) < REL_MISS:
                return True
        return False

    def _release(self, t, X):
        """交回導航參考：以目前參考與名目的差平順收回（smoothstep，REL_S 秒）。"""
        r = self.rel
        for k, Xk in enumerate(X):
            u = min(max((t + k * self.ref_dt - r['t0']) / REL_S, 0.0), 1.0)
            w = 1.0 - u * u * (3 - 2 * u)
            Xk[0, 2] += w * r['d'][0]
            Xk[1, 2] += w * r['d'][1]
        if t - r['t0'] >= REL_S:
            self.rel = None
        return dict(topo=True, cls='rel')

    def apply(self, t, q, v_b, X, obs, dt, path=None):
        """X：參考視窗（SE2 串列，就地改）。path：世界座標全域路徑（(n,2)；None ⇒ 沿視窗方向直線外推）。沒有衝突 ⇒ 不改、回 None。"""
        q2 = np.asarray(q[:2], float)
        self.peds.step(t, q2, obs)
        if not self.peds.G and not self.active:
            return self._release(t, X) if self.rel is not None else None
        Pw = np.array([[float(Xk[0, 2]), float(Xk[1, 2])] for Xk in X])
        vn = float(np.linalg.norm(np.diff(Pw, axis=0), axis=1).sum()) / max((len(X) - 1) * float(self.ref_dt), 1e-3)
        if vn < 0.05 and not self.active:
            return None
        vn, ext = min(max(vn, 0.05), VMAX), path is None or len(path) < 2
        if ext:
            e = (Pw[-1] - Pw[0]) / max(float(np.linalg.norm(Pw[-1] - Pw[0])), 1e-6)
            path = np.vstack([Pw, Pw[-1] + 3.0 * e])
        ok, t1 = self._nominal(q2, path, ext, vn)
        if ok and self.active and REL_PASS > 0 and self._coming(q2):
            ok = False                                                # 還在走過來 ⇒ 繼續讓，等他過去
        if ok:
            self.t_conf = None
            if not self.active:
                return self._release(t, X) if self.rel is not None else None
            self.t_clear = t if self.t_clear is None else self.t_clear
            if t - self.t_clear >= CLEAR_S:
                self.rel = dict(t0=t, d=self.p - Pw[0])
                self.active, self.plan, self.key, self.t_clear, self.pl = False, None, None, None, None
                self.log.append(dict(t=round(t, 2), what='yield_topo_release'))
                return self._release(t, X)
        else:
            self.t_clear = None
            self.t_conf = t if self.t_conf is None else self.t_conf
        if not self.active:
            if t - self.t_conf < min(max(TRIG * (t1 - 2.0), 0.0), 0.8):   # 還早的衝突要連續看到久一點才介入（速度估計還在收斂、假行人會自己消失）
                return None
            self.active, self.p, self.v, self.t_plan, self.rel, self.pl = True, q2.copy(), np.asarray(v_b, float)[:2].copy(), -9.0, None, self.PL()
        if t - self.t_plan >= PLAN_DT - 1e-6:
            st = np.array([[float(o['x']), float(o['y'])] for o in (obs or []) if o.get('static')]).reshape(-1, 2)
            st = st[np.linalg.norm(st - q2, axis=1) < 3.0] if len(st) else st
            W, key, inf = self.pl.plan(Ctx(t, q2, self.v, path, ext, vn, self.peds.G, st[::max(1, len(st) // 24)], self.plan, bool(self.manip)))
            self.plan, self.t_plan = dict(t0=t, W=W), t
            if key != self.key:
                self.log.append(dict(t=round(t, 2), what='yield_topo', cls=key, vn=round(vn, 3), gm=[[round(float(z), 2) for z in k.x] for k in self.peds.G[:3]], **inf))
                self.key = key
        e = self.p - q2
        ne = float(np.linalg.norm(e))
        if ne > 0.12:                                                 # 參考離車太遠（被 CBF／限速擋住）⇒ 拉回，避免越積越遠
            self.p = q2 + 0.12 * e / ne
        W = self.plan['W']
        a_, p, v, n1 = 1.0 - math.exp(-float(self.ref_dt) / TAU_V), self.p.copy(), self.v.copy(), None
        x = t - self.plan['t0'] + self.ref_dt * np.arange(len(X))
        A = np.c_[np.interp(x, TG, W[:, 0]), np.interp(x, TG, W[:, 1])]
        B = np.c_[np.interp(x + DTP, TG, W[:, 0]), np.interp(x + DTP, TG, W[:, 1])]
        for k, Xk in enumerate(X):
            if k:
                ve = (B[k - 1] - A[k - 1]) / DTP + 0.4 * (A[k - 1] - p)   # 計畫速度＋小增益拉回計畫位置
                ve = ve * min(1.0, VMAX / max(float(math.hypot(*ve)), 1e-9))
                v = v + a_ * (ve - v)
                p = p + v * self.ref_dt
                if k == 1:
                    n1 = (p.copy(), v.copy())
            Xk[0, 2], Xk[1, 2] = float(p[0]), float(p[1])
        r = min(1.0, float(dt) / float(self.ref_dt))
        self.p, self.v = self.p + r * (n1[0] - self.p), self.v + r * (n1[1] - self.v)
        return dict(topo=True, cls=self.key)


class OldKF(YS.YieldSide):
    """對照：原會車層（選項表不變），只把行人速度估計換成同一個卡爾曼。"""
    def __init__(self):
        super().__init__()
        self.peds = Peds()

    def _smooth(self, obs, t):
        if self._t_G == t:
            return
        self.peds.step(float(t), self._q2, obs)
        G = []
        for k in self.peds.trk:
            if abs(k.seen - t) > 0.3:
                continue
            d = k.x[:2] - self._q2
            G.append(dict(P=(k.x[:2] - YS.R_MIN * d / max(float(np.linalg.norm(d)), 1e-6))[None], v=k.x[2:].copy(), r=0.0, age=float(t) - k.t0))
        self._G, self._t_G = G, float(t)

    def apply(self, t, q, v_b, X, obs, dt, path=None):
        self._q2 = np.asarray(q[:2], float)
        return super().apply(t, q, v_b, X, obs, dt)


def make(kind):
    return OldKF() if kind == 'old_kf' else Layer(kind)


TopoYield = Layer                                                     # 舊名（yield_bench 用）
