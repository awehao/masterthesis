"""後續研究 B：強化學習（12/15 Howard 同意 SAC）的執行端——在控制工作程序內、與 weights.py 同一個包裝點（GMPC.solve 最外層）。

每 RL_EVERY 次外層求解（穿門／取物每拍一次 ⇒ 預設 10＝0.5 s）做一次決策：
  狀態 s（features()，22 維）⇒ 策略（numpy 小網路，參數檔 RL_POLICY；檔案不存在＝探索用的固定高斯）⇒ 動作 a∈(−1,1)⁴
  ⇒ 目標對數倍率 log m＝log m_base[段落] ＋ RL_SCALE·a（kq, kb, ka, kw）；RL_RAMP 次外層呼叫內線性過渡。
倍率語意固定為 B_W_ONCE（只套最外層；實際倍率＝m）。基準 RL_BASE＝'drive=kq,kb,ka,kw;reach=…;carry=…'（實際倍率）。
RL_LOG＝記錄路徑前綴（每個程序寫 <前綴>.<pid>.jsonl）：每次決策一行（s、a、段落、倍率、上一區間的原始量：
外層呼叫數、底盤／手臂速度二次差平方和、最近障礙物距離最小值）。獎勵由訓練端依記錄＋段落評分計算（改獎勵不必重跑）。
RL_DET=1：評估用，取策略均值、不取樣。RL_SEED：探索亂數種子。
只在 RL_LOG 或 RL_POLICY 有設時由 weights.install() 啟用；沒設＝不匯入、行為不變。"""
import json
import math
import os
import time

import numpy as np

KEYS = ('kq', 'kb', 'ka', 'kw')
GROUPS = ('drive', 'reach', 'carry')
EVERY = int(os.environ.get('RL_EVERY', '10'))
RAMP = int(os.environ.get('RL_RAMP', '5'))
SCALE = float(os.environ.get('RL_SCALE', str(math.log(3.0))))
DET = os.environ.get('RL_DET', '0') == '1'
EXPLORE_STD = float(os.environ.get('RL_EXPLORE_STD', '0.5'))           # 沒有策略檔時：a＝tanh(N(0, σ))
SPEED = os.environ.get('RL_SPEED', '0') == '1'                       # 12/16 Howard「RL 學權重跟車速」：動作加底盤／手臂速度比例（weights.speed_govern），狀態加目標與空間特徵
SPD_SCALE = float(os.environ.get('RL_SPD_SCALE', str(math.log(3.0))))   # 速度比例＝min(1, exp(SPD_SCALE·a))：a≥0 ⇒ 開到上限（預設＝永遠最快那組），a＝−1 ⇒ 1/3
OTHER_GROUP = os.environ.get('B_W_OBJ_ONLY', '0') == '1' or SPEED     # 不屬於三組的段落用 other 基準（原權重）；原 RL 設定（未開速度、未開 OBJ_ONLY）＝沿用 drive
OBS_DIM = 22 + (9 if SPEED else 0)
ACT_DIM = 4 + (2 if SPEED else 0)


def parse_base(s):
    out = {g: dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0) for g in GROUPS + ('other',)}   # other＝不屬於三組（開門、把手…）：預設原權重（12/16：F 的手臂倍率套到門把會抓不到）
    for part in (s or '').split(';'):
        if '=' not in part:
            continue
        g, v = part.split('=', 1)
        vals = [float(x) for x in v.split(',')]
        out[g.strip()] = dict(zip(KEYS, vals))
    return out


def _yaw(X):
    return math.atan2(float(X[1][0]), float(X[0][0]))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def features(X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, g, logm):
    """22 維：段落 one-hot(4)、底盤追蹤誤差（車體座標 ex, ey, eθ）、參考視窗終點距離、底盤速度／角速度、參考速度（起／終）、
    最近障礙物（距離、接近速度、碰面時間）、手臂（上一命令最大角速度、設定點落後、TCP 目標視窗位移）、目前對數倍率(4)。都已除以典型尺度。"""
    X = np.asarray(X_now, float)
    p, th = X[:2, 2], _yaw(X)
    R0 = np.asarray(X_ref_win[0], float)
    ew = R0[:2, 2] - p
    c, s_ = math.cos(th), math.sin(th)
    ex, ey = c * ew[0] + s_ * ew[1], -s_ * ew[0] + c * ew[1]
    eth = _wrap(_yaw(R0) - th)
    dh = float(np.linalg.norm(np.asarray(X_ref_win[-1], float)[:2, 2] - p))
    xp = np.asarray(xi_prev, float)
    v, w = float(np.hypot(xp[0], xp[1])), abs(float(xp[2]))
    xr = np.asarray(xi_ref_win, float)
    vr0, vr1 = float(np.hypot(*xr[0][:2])), float(np.hypot(*xr[-1][:2]))
    vw = np.array([c * xp[0] - s_ * xp[1], s_ * xp[0] + c * xp[1]])
    dmin, close, ttc = 5.0, 0.0, 5.0
    for o in obstacles or []:
        rel = np.array([float(o['x']) - p[0], float(o['y']) - p[1]])
        nr = float(np.linalg.norm(rel))
        d = nr - float(o.get('radius', 0.0))
        if d < dmin:
            rv = np.array([float(o.get('vx', 0.0)), float(o.get('vy', 0.0))]) - vw
            dmin = d
            close = -float(rel @ rv) / max(nr, 1e-6)
            ttc = min(max(d, 0.0) / close, 5.0) if close > 1e-3 else 5.0
    ua = ds = dT = 0.0
    if arm is not None and arm.get('mode') == 'active':
        ua = float(np.abs(np.asarray(arm.get('u_arm_prev', np.zeros(6)), float)).max())
        if arm.get('s_arm') is not None and arm.get('q_arm') is not None:
            ds = float(np.abs(np.asarray(arm['s_arm'], float) - np.asarray(arm['q_arm'], float)).max())
        Ts = arm.get('T_seq')
        if Ts is not None and len(Ts) > 1:
            dT = float(np.linalg.norm(np.asarray(Ts[-1], float)[:3, 3] - np.asarray(Ts[0], float)[:3, 3]))
    oh = [1.0 if g == x else 0.0 for x in GROUPS] + [1.0 if g not in GROUPS else 0.0]
    f = oh + [ex / 0.2, ey / 0.2, eth / 0.3, dh / 1.0, v / 0.3, w / 0.5, vr0 / 0.3, vr1 / 0.3,
              min(dmin, 2.5) / 2.0, close / 0.5, ttc / 5.0, ua / 1.0, ds / 0.1, dT / 0.5] + [float(logm[k]) / SCALE for k in KEYS]
    if SPEED:                                                         # 目標（TCP 目標視窗終點相對底盤的水平距離、高度）、夾的是什麼、這個位置能開多快（選位最高檔／輪級）、目前速度比例
        td = th_ = 0.0
        if arm is not None and arm.get('mode') == 'active' and arm.get('T_seq') is not None and len(arm['T_seq']):
            pt = np.asarray(arm['T_seq'][-1], float)[:3, 3]
            td, th_ = float(np.hypot(pt[0] - p[0], pt[1] - p[1])), float(pt[2])
            if td > 1.5:                                              # 放盒／收臂段的 T_seq 是車體座標（fk 底盤歸零）；手臂伸不到 1.5 m ⇒ 改用車體座標距離
                td = float(np.hypot(pt[0], pt[1]))
        ob = (_CTX or {}).get('obj')
        f += [td / 0.6, th_ / 0.6] + [1.0 if ob == x else 0.0 for x in ('cyl', 'marker', 'handle')] + [1.0 if ob not in ('cyl', 'marker', 'handle') else 0.0] + \
             [float((_CTX or {}).get('v_sel', 1.0)), float((_CTX or {}).get('f_lat', (_CTX or {}).get('f_b', 1.0))), float((_CTX or {}).get('f_a', 1.0))]   # 12/17 底盤比例特徵＝這次夾取鎖住的經過比例
    return np.clip(np.nan_to_num(np.asarray(f, float), nan=0.0, posinf=5.0, neginf=-5.0), -5.0, 5.0)


_CTX = None                                                           # Actor 建立時指向 weights.CTX（features 讀目標／空間特徵）


class Policy:
    """numpy 前向：MLP（ReLU）⇒ 均值 μ、對數標準差 log σ；a＝tanh(μ＋σ·ε)。參數檔由訓練端（sac_train.py）輸出。"""
    def __init__(self, path, rng):
        self.rng, self.P = rng, None
        if path and os.path.exists(path):
            z = np.load(path)
            self.P = {k: z[k] for k in z.files}
            self.version = int(self.P.get('version', np.array(0)))
        else:
            self.version = -1

    def act(self, s):
        if self.P is None:
            mu, std = np.zeros(ACT_DIM), np.full(ACT_DIM, EXPLORE_STD)
        else:
            h = s
            i = 0
            while 'W%d' % i in self.P:
                h = np.maximum(self.P['W%d' % i] @ h + self.P['b%d' % i], 0.0)
                i += 1
            mu = self.P['Wm'] @ h + self.P['bm']
            std = np.exp(np.clip(self.P['Ws'] @ h + self.P['bs'], -5.0, 1.0))
        u = mu if DET else mu + std * self.rng.standard_normal(ACT_DIM)
        return np.tanh(u), np.tanh(mu)


class Actor:
    """weights.install() 每次外層求解呼叫 __call__ 取當拍倍率。"""
    def __init__(self, ctx):
        global _CTX
        self.ctx = ctx
        _CTX = ctx
        self.base = parse_base(os.environ.get('RL_BASE', ''))
        seed = int(os.environ.get('RL_SEED', str(os.getpid())))
        self.pol = Policy(os.environ.get('RL_POLICY'), np.random.default_rng(seed))
        self.log_prefix = os.environ.get('RL_LOG')
        self.fh, self.pid = None, None
        self.n, self.k = 0, 0                                         # 外層呼叫數、決策數
        self.cur = None                                               # 目前對數倍率
        self.frm, self.tgt, self.rk = None, None, 0
        self.a = np.zeros(ACT_DIM)
        self._reset_acc()

    def _reset_acc(self):
        self.acc = dict(n=0, jb=0.0, ja=0.0, dmin=9.0, v_hist=[], a_hist=[])

    def _log(self, rec):
        if not self.log_prefix:
            return
        if self.fh is None or self.pid != os.getpid():                # fork 之後各程序自己開檔
            self.pid = os.getpid()
            self.fh = open('%s.%d.jsonl' % (self.log_prefix, self.pid), 'a', buffering=1)
        self.fh.write(json.dumps(rec) + '\n')

    def _accum(self, xi_prev, arm, obstacles, X_now):
        A = self.acc
        A['n'] += 1
        A['v_hist'] = (A['v_hist'] + [np.asarray(xi_prev, float).copy()])[-3:]
        if arm is not None and arm.get('u_arm_prev') is not None:
            A['a_hist'] = (A['a_hist'] + [np.asarray(arm['u_arm_prev'], float).copy()])[-3:]
        if len(A['v_hist']) == 3:
            d2 = A['v_hist'][2] - 2 * A['v_hist'][1] + A['v_hist'][0]
            A['jb'] += float(d2 @ d2)
        if len(A['a_hist']) == 3:
            d2 = A['a_hist'][2] - 2 * A['a_hist'][1] + A['a_hist'][0]
            A['ja'] += float(d2 @ d2)
        X = np.asarray(X_now, float)
        for o in obstacles or []:
            A['dmin'] = min(A['dmin'], float(np.hypot(float(o['x']) - X[0, 2], float(o['y']) - X[1, 2])) - float(o.get('radius', 0.0)))

    def __call__(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, group_of):
        g = group_of(self.ctx.get('mode'), self.ctx.get('phase')) or ('other' if OTHER_GROUP else 'drive')
        self._accum(xi_prev, arm, obstacles, X_now)
        if self.cur is None:
            self.cur = {k: math.log(self.base[g][k]) for k in KEYS}
        if self.n % EVERY == 0:                                       # 決策
            s = features(X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, g, {k: self.cur[k] - math.log(self.base[g][k]) for k in KEYS})
            a, a_mean = self.pol.act(s)
            self.a = a
            self.tgt = {k: math.log(self.base[g][k]) + SCALE * float(a[i]) for i, k in enumerate(KEYS)}
            spd = None
            if SPEED:                                                 # 速度比例：段落開始時控制器才讀（放盒、收臂、取物封包）⇒ 決策時直接設
                spd = dict(f_b=round(min(1.0, math.exp(SPD_SCALE * float(a[4]))), 4), f_a=round(min(1.0, math.exp(SPD_SCALE * float(a[5]))), 4))
                if getattr(self, 'govern', None) is not None:          # weights.install 掛上 weights.speed_govern
                    self.govern(spd['f_b'], spd['f_a'])
            self.frm, self.rk = dict(self.cur), 0
            A = self.acc
            self._log(dict(k=self.k, n=self.n, w=round(time.time(), 3), g=g, mode=self.ctx.get('mode'), phase=self.ctx.get('phase'), pol=self.pol.version,
                           s=[round(float(x), 5) for x in s], a=[round(float(x), 5) for x in a], a_mean=[round(float(x), 5) for x in a_mean],
                           m={k: round(math.exp(v), 4) for k, v in self.tgt.items()}, spd=spd, obj=self.ctx.get('obj'),
                           prev=dict(n=A['n'], jb=A['jb'], ja=A['ja'], dmin=round(A['dmin'], 4))))
            self._reset_acc()
            self.k += 1
        self.n += 1
        if self.frm is not None:
            self.rk += 1
            al = min(1.0, self.rk / max(RAMP, 1))
            self.cur = {k: (1 - al) * self.frm[k] + al * self.tgt[k] for k in KEYS}
            if al >= 1.0:
                self.frm = None
        return {k: math.exp(v) for k, v in self.cur.items()}

    def close(self):
        A = self.acc
        self._log(dict(k=self.k, n=self.n, w=round(time.time(), 3), end=True, prev=dict(n=A['n'], jb=A['jb'], ja=A['ja'], dmin=round(A['dmin'], 4))))
