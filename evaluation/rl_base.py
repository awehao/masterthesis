#!/usr/bin/env python3
"""強化學習對手：底盤速度由訓練好的策略決定，手臂沿用 Holistic 那支的反解（扣掉底盤的速度，跟夾爪軌跡）。12/30 建立，預設關。
HOLISTIC=1 HOL_SPCOMP=1 HOL_MOTM=1 …（同 Holistic 組）再加 RL_BASE=<policy.npz>。訓練環境和觀測定義在 後續研究/F_拉開差距的任務/強化學習對手/環境.py，這裡要逐項一樣（核對_觀測.py 對過）。
只管「手和車一起動」的段落；純行駛、持物、收臂時底盤照導航（跟 Holistic 組一樣）。"""
import math, os
import numpy as np
import gmpc_wb_ramp as GR

AHEAD, BAHEAD, NRAY, RMAX = (1, 5, 10, 20), (10, 20), 24, 2.0
_P = _LOG = None


def _wrap(a): return math.atan2(math.sin(a), math.cos(a))


class Policy:
    def __init__(self, path):
        z = np.load(path); self.mode = str(z['mode']); self.W = [z['W%d' % i] for i in range(4)]; self.b = [z['b%d' % i] for i in range(4)]; self.g = [z['g%d' % i] for i in range(2)]; self.h = [z['h%d' % i] for i in range(2)]
        self.dA, self.lo, self.hi = z['dA'], z['lo'], z['hi']; self.v2 = int(z['ver']) >= 2 if 'ver' in z.files else False; self.v3 = int(z['ver']) >= 3 if 'ver' in z.files else False     # 第二版：障礙點放大到 0.17 m 再看；不看距離變化量，改看障礙物速度（主程式給的是每拍會換的稀疏點，看變化量會抖）

    def __call__(self, o):                                  # 平均值出招（考試時不加隨機）
        x = np.asarray(o, float)
        for i in range(3):
            x = self.W[i] @ x + self.b[i]
            if i < 2: x = (x - x.mean()) / math.sqrt(x.var() + 1e-5) * self.g[i] + self.h[i]
            x = np.maximum(x, 0)
        return np.tanh((self.W[3] @ x + self.b[3])[:3])


def nav_v(q, X0, X1, dt):                                    # 底盤直接追參考（mode='nav' 的底）
    d = np.r_[X1[:2] - X0[:2], _wrap(X1[2] - X0[2])]; er = np.r_[X0[:2] - q[:2], _wrap(X0[2] - q[2])]; v = d / dt + 1.5 * er; c, s = math.cos(q[2]), math.sin(q[2]); return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]])


def rays(q, obs, see=0.0):
    a = q[2] + np.arange(NRAY) * (2 * math.pi / NRAY); d = np.c_[np.cos(a), np.sin(a)]
    if not obs: return np.ones(NRAY)
    O = np.array([[float(o['x']) - q[0], float(o['y']) - q[1], max(float(o.get('radius', 0.0)), see)] for o in obs]); b = d @ O[:, :2].T; h = O[:, 2] ** 2 - ((O[:, :2] ** 2).sum(1) - b ** 2)
    t = np.where((h > 0) & (b > 0), b - np.sqrt(np.maximum(h, 0)), RMAX); return np.clip(t.min(1), 0, RMAX) / RMAX


def ray_v(q, obs, see=0.0):
    """每一道看到的那個障礙物，沿這道方向的速度（往我這邊來＝負），±1 m/s 內；第二版用這個取代距離變化量。"""
    if not obs: return np.zeros(NRAY)
    a = q[2] + np.arange(NRAY) * (2 * math.pi / NRAY); d = np.c_[np.cos(a), np.sin(a)]; O = np.array([[float(o['x']) - q[0], float(o['y']) - q[1], max(float(o.get('radius', 0.0)), see), float(o.get('vx', 0.0)), float(o.get('vy', 0.0))] for o in obs])
    b = d @ O[:, :2].T; h = O[:, 2] ** 2 - ((O[:, :2] ** 2).sum(1) - b ** 2); t = np.where((h > 0) & (b > 0), b - np.sqrt(np.maximum(h, 0)), RMAX); i = t.argmin(1)
    return np.where(t.min(1) < RMAX, np.clip((O[i, 3:] * d).sum(1), -1, 1), 0.0)


def leaf_pts(phi):
    """第三版：門扇沿長度排 12 個點（門軸在原點、長 0.95 m，角度跟控制器用的 phi 一樣），跟訓練環境相同。"""
    return [] if phi is None else [dict(x=math.cos(phi) * x, y=-math.sin(phi) * x, radius=0.17, vx=0.0, vy=0.0) for x in np.linspace(0, 0.95, 12)]


def observe(K, tcp, q9, va, ub, T_seq, X_ref, ray, ray0):
    """q9：底盤 x, y, θ 和手臂 6 軸；T_seq：現在起每 0.05 s 一個夾爪位姿（N+1）；X_ref：底盤參考（N+1，x, y, θ）。"""
    T, _ = GR.FastChain.of(K, tcp).fk_jac(q9); c, s = math.cos(q9[2]), math.sin(q9[2]); Rt = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]]); Re, pe = T[:3, :3], T[:3, 3]; N = len(T_seq) - 1
    L = [Rt @ (pe - np.r_[q9[:2], 0]), (Rt @ Re)[:, :2].reshape(-1)]
    for k in AHEAD:
        Tk = T_seq[min(k, N)]; L += [Rt @ (Tk[:3, 3] - pe) * 3, Rt @ GR._rot_err_world(Re, Tk[:3, :3])]
    for k in BAHEAD:
        X = X_ref[min(k, len(X_ref) - 1)]; d = X[:2] - q9[:2]; L.append(np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], _wrap(X[2] - q9[2])]) * 3)
    mv = [k for k in range(N) if np.abs(T_seq[k + 1] - T_seq[k]).max() > 1e-6]; left = (mv[-1] + 1 if mv else 0) / 20.0          # 參考還會動幾拍
    return np.concatenate(L + [[min(left, 1.0)], q9[3:] / 3, va, np.asarray(ub) * 3, ray, (ray - ray0) * 10])


def act(K, tcp, q9, va, xi_prev, T_seq, X_ref, obstacles, lo, hi, dt, st, phi=None, shut=None):
    """回傳本拍底盤速度（本體座標）。st：跨拍狀態（上一圈距離、底盤實際速度）。"""
    global _P
    if _P is None: _P = Policy(os.environ['RL_BASE'])
    ub = 0.4 * np.asarray(st.get('ub', xi_prev), float) + 0.6 * np.asarray(xi_prev, float); st['ub'] = ub
    if _P.v3: obstacles = list(obstacles or []) + leaf_pts(phi)
    r = rays(q9, obstacles, 0.17 if _P.v2 else 0.0); ob = observe(K, tcp, q9, va, ub, T_seq, X_ref, r, r - ray_v(q9, obstacles, 0.17) / 10 if _P.v2 else st.get('ray', r)); a = _P(ob); st['ray'] = r
    if os.environ.get('RL_LOG'):                            # 診斷：每次呼叫的輸入與出招存下來（預設關）
        global _LOG
        if _LOG is None: _LOG = open(os.environ['RL_LOG'], 'ab', buffering=0)
        import pickle, time
        _LOG.write(pickle.dumps(dict(w=time.time(), sid=id(st), q=np.array(q9), va=np.array(va), xp=np.array(xi_prev), ub=ub, T=np.asarray(T_seq)[:, :3], X=np.array(X_ref), o=[(float(o['x']), float(o['y']), float(o.get('radius', 0.0))) for o in (obstacles or [])], ob=ob, a=a, lo=np.array(lo), hi=np.array(hi)), protocol=4))
    if _P.mode == 'nav': u = np.clip(nav_v(q9, X_ref[0], X_ref[1], dt) + a * _P.dA, _P.lo, _P.hi)
    else: u = np.where(a >= 0, a * _P.hi, -a * _P.lo)
    if _P.v2 and ob[39] == 0.0 and shut is not False: u = np.zeros(3)             # 手的目標已經不動（等夾爪合上）⇒ 底盤減速停住、手臂自己抓準；還在慢慢轉的話，接著的開門計算一開始就無解
    return np.minimum(np.maximum(u, lo), hi)
