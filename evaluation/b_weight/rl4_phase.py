"""後續研究 B rl_4（12/18）：分階段速度決策（課程第一階段：權重固定 F，只學速度）。

依 12/17 外部建議＋分階段速度檢查（scenario_panel_phase_1）：
  - 放盒／收臂軌跡時間在進入該段時決定（door_pick_ctrl._bin_start）⇒ 每段開始時決策一次，不再每 0.5 s 改。
  - 動作 a∈[−1,1]，a＝0 ⇒ 完整 F（倍率 1）；分段對數映射：a≥0 ⇒ hi^a、a<0 ⇒ lo^(−a)（a≥0 不再全部頂到最快）。
決策點（同一個控制工作程序）：
  grasp：取物封包到控制器時（weights.speed_packet）：抓取點／抓取線速度＝min(0.10·倍率, 選位可行最高檔)；需 PICK_V_AUTO=1 讓選位算可行最高檔。
  bin  ：door_pick_ctrl._bin_start('BIN_MOVE')：D2_BIN_V／D2_BIN_QD＝F 值×倍率。
  stow ：door_pick_ctrl._bin_start('BIN_STOW')：D2_BIN_STOW_V／D2_BIN_STOW_QD＝F 值×倍率。
狀態（OBS_DIM＝10）：階段 one-hot(3)、該段手臂最大關節位移、底盤速度、最近動態障礙物距離（現在、3 s 等速預測最小）、碰面時間、
  抓取可行最高檔餘裕、偏置。障礙物由 weights 包裝的每次外層求解 observe() 更新。
開關：RL4=1。RL4_POLICY＝策略檔（不存在＝探索用 tanh(N(0, RL4_EXPLORE_STD))）；RL4_LOG＝記錄前綴（<前綴>.<pid>.jsonl，每決策一行）；
  RL4_DET=1 取均值；RL4_SEED；RL4_RANGE＝'grasp=lo,hi;bin=lo,hi;stow=lo,hi'。沒設 RL4＝不匯入、行為不變。
  RL4_GRASP（12/18 第二份審查）：rl＝抓取由 RL 決策（預設）；f＝不決策、抓取速度固定 F（≤ 選位可行檔）；off＝不碰取物封包（配合 PICK_V_AUTO=0 ⇒ 原選位＋原速）。"""
import json
import math
import os
import time

import numpy as np

ON = os.environ.get('RL4', '0') == '1'
PHASES = ('grasp', 'bin', 'stow')
OBS_DIM, ACT_DIM = 10, 1
DET = os.environ.get('RL4_DET', '0') == '1'
EXPLORE_STD = float(os.environ.get('RL4_EXPLORE_STD', '0.5'))
F_VAL = dict(grasp=dict(v=0.10), bin=dict(v=0.15, qd=0.8), stow=dict(v=0.15, qd=0.8))   # F（task.env：PICK_FLOW_V_CYL／D2_BIN_V／D2_BIN_QD）
V_HW, QD_HW = 0.2775, 3.0                                                  # 輪級單軸上限、Lite 6 關節速度（留 5%）


def _parse_range(s):
    R = dict(grasp=(0.75, 1.5), bin=(0.75, 1.5), stow=(0.75, 2.0))
    for it in (s or '').split(';'):
        if '=' in it:
            k, v = it.split('=', 1)
            lo, hi = (float(x) for x in v.split(','))
            R[k.strip()] = (lo, hi)
    return R


RANGE = _parse_range(os.environ.get('RL4_RANGE', ''))
GRASP_MODE = os.environ.get('RL4_GRASP', 'rl')
# 12/18 第二階段 b：狀態只看行人（排除家具 static、速度 <0.1 m/s 的障礙物），預測窗 RL4_OBS_H 秒（預設 8，涵蓋放盒＋收臂）；
# 三個欄位改成 行人目前距離（≤5 m）／預測窗內最近距離（≤2.5 m）／到最近的時間（÷窗長）。預設 'all'＝原本（最近障礙物、3 s）。
OBS_MODE = os.environ.get('RL4_OBS', 'all')
OBS_H = float(os.environ.get('RL4_OBS_H', '8.0'))
# 12/18 手寫規則對照（不經策略）：'bin=1.0,1.15,1.5;stow=0.5,0.9,1.8' ＝ 該段開始時行人預測最近距離（RL4_OBS=walker 的 dpred，m）< 門檻 ⇒ 慢倍率，否則快倍率。預設空＝用策略。
RULE = {}
for _it in filter(None, os.environ.get('RL4_RULE', '').split(';')):
    _k, _v = _it.split('=')
    RULE[_k.strip()] = tuple(float(x) for x in _v.split(','))


def factor(ph, a):
    lo, hi = RANGE[ph]
    a = float(a)
    return math.exp(a * math.log(hi)) if a >= 0 else math.exp(-a * math.log(lo))


class _Policy:
    """numpy 前向（與 sac_train.Actor.export 同格式）：a＝tanh(μ＋σ·ε)。"""
    def __init__(self, path, rng):
        self.rng, self.P, self.version = rng, None, -1
        if path and os.path.exists(path):
            z = np.load(path)
            self.P = {k: z[k] for k in z.files}
            self.version = int(self.P.get('version', np.array(0)))

    def act(self, s):
        if self.P is None:
            mu, std = np.zeros(ACT_DIM), np.full(ACT_DIM, EXPLORE_STD)
        else:
            h, i = s, 0
            while 'W%d' % i in self.P:
                h = np.maximum(self.P['W%d' % i] @ h + self.P['b%d' % i], 0.0)
                i += 1
            mu = self.P['Wm'] @ h + self.P['bm']
            std = np.exp(np.clip(self.P['Ws'] @ h + self.P['bs'], -5.0, 1.0))
        u = mu if DET else mu + std * self.rng.standard_normal(ACT_DIM)
        return np.tanh(u), np.tanh(mu)


class _State:
    def __init__(self):
        self.pol = None
        self.fh, self.pid = None, None
        self.k = 0
        self.obs = dict(v=0.0, dmin=5.0, dpred=5.0, ttc=5.0)
        self.dec = {}

    def policy(self):
        if self.pol is None:
            self.pol = _Policy(os.environ.get('RL4_POLICY'), np.random.default_rng(int(os.environ.get('RL4_SEED', str(os.getpid())))))
        return self.pol

    def log(self, rec):
        pre = os.environ.get('RL4_LOG')
        if not pre:
            return
        if self.fh is None or self.pid != os.getpid():
            self.pid = os.getpid()
            os.makedirs(os.path.dirname(pre) or '.', exist_ok=True)   # 12/19 最終比較 rl_4s2b/final_logs 不存在 ⇒ 開檔例外讓控制器停下（spf1_p1_s2_r1）
            self.fh = open('%s.%d.jsonl' % (pre, self.pid), 'a', buffering=1)
        self.fh.write(json.dumps(rec) + '\n')


ST = _State()


def observe(X_now, xi_prev, obstacles):
    """每次外層求解（weights 包裝）：底盤速度、最近動態障礙物距離／3 s 等速預測最小距離／碰面時間。"""
    try:
        X = np.asarray(X_now, float)
        p = X[:2, 2]
        th = math.atan2(X[1, 0], X[0, 0])
        xp = np.asarray(xi_prev, float)
        c, s_ = math.cos(th), math.sin(th)
        vw = np.array([c * xp[0] - s_ * xp[1], s_ * xp[0] + c * xp[1]])
        if OBS_MODE == 'walker':
            dw, dca, tca = 5.0, 5.0, OBS_H
            for o in obstacles or []:
                vo = np.array([float(o.get('vx', 0.0)), float(o.get('vy', 0.0))])
                if o.get('static') or float(np.hypot(*vo)) < 0.1:
                    continue
                rel = np.array([float(o['x']) - p[0], float(o['y']) - p[1]])
                r = float(o.get('radius', 0.0))
                rv = vo - vw
                vv = float(rv @ rv)
                t_ = 0.0 if vv < 1e-9 else min(max(-float(rel @ rv) / vv, 0.0), OBS_H)
                dw = min(dw, float(np.linalg.norm(rel)) - r)
                dp = float(np.linalg.norm(rel + rv * t_)) - r
                if dp < dca:
                    dca, tca = dp, t_
            ST.obs = dict(v=float(np.hypot(xp[0], xp[1])), dmin=dw, dpred=dca, ttc=tca)
            return
        dmin, dpred, ttc = 5.0, 5.0, 5.0
        for o in obstacles or []:
            rel = np.array([float(o['x']) - p[0], float(o['y']) - p[1]])
            r = float(o.get('radius', 0.0))
            rv = np.array([float(o.get('vx', 0.0)), float(o.get('vy', 0.0))]) - vw
            d = float(np.linalg.norm(rel)) - r
            vv = float(rv @ rv)
            t_ = 0.0 if vv < 1e-9 else min(max(-float(rel @ rv) / vv, 0.0), 3.0)
            dp = float(np.linalg.norm(rel + rv * t_)) - r
            if d < dmin:
                dmin = d
                close = -float(rel @ rv) / max(float(np.linalg.norm(rel)), 1e-6)
                ttc = min(max(d, 0.0) / close, 5.0) if close > 1e-3 else 5.0
            dpred = min(dpred, dp)
        ST.obs = dict(v=float(np.hypot(xp[0], xp[1])), dmin=dmin, dpred=dpred, ttc=ttc)
    except Exception:
        pass


def features(ph, dq=0.0, vsel=0.0):
    o = ST.obs
    if OBS_MODE == 'walker':
        f = [1.0 if ph == x else 0.0 for x in PHASES] + [dq / 3.0, o['v'] / 0.3, min(o['dmin'], 5.0) / 4.0, min(o['dpred'], 2.5) / 2.0, o['ttc'] / OBS_H, vsel, 1.0]
    else:
        f = [1.0 if ph == x else 0.0 for x in PHASES] + [dq / 3.0, o['v'] / 0.3, min(o['dmin'], 2.5) / 2.0, min(o['dpred'], 2.5) / 2.0, o['ttc'] / 5.0, vsel, 1.0]
    return np.clip(np.nan_to_num(np.asarray(f, float), nan=0.0, posinf=5.0, neginf=-5.0), -5.0, 5.0)


def decide(ph, dq=0.0, vsel=0.0, extra=None):
    s = features(ph, dq, vsel)
    if ph in RULE:
        thr, f_slow, f_fast = RULE[ph]
        f = f_slow if ST.obs['dpred'] < thr else f_fast
        ST.dec[ph] = f
        ST.log(dict(k=ST.k, ph=ph, w=round(time.time(), 3), pol='rule', s=[round(float(x), 5) for x in s], a=[0.0], a_mean=[0.0], f=round(f, 4),
                    extra=dict(rule=list(RULE[ph]), dpred=round(float(ST.obs['dpred']), 3))))
        ST.k += 1
        return f
    a, a_mean = ST.policy().act(s)
    f = factor(ph, a[0])
    ST.dec[ph] = f
    ST.log(dict(k=ST.k, ph=ph, w=round(time.time(), 3), pol=ST.policy().version, s=[round(float(x), 5) for x in s],
                a=[round(float(x), 5) for x in a], a_mean=[round(float(x), 5) for x in a_mean], f=round(f, 4), extra=extra))
    ST.k += 1
    return f


def phase_hook(ctrl, ph, dq):
    """door_pick_ctrl._bin_start 在算軌跡時間前呼叫：設該段的關節速度／底盤框（改模組變數；之後同段都用這組）。"""
    import sys
    PK = sys.modules.get('door_pick_ctrl')
    if PK is None:
        return
    key = 'bin' if ph == 'BIN_MOVE' else ('stow' if ph == 'BIN_STOW' else None)
    if key is None:
        return
    f = decide(key, dq=float(dq))
    v, qd = min(F_VAL[key]['v'] * f, 0.95 * V_HW), min(F_VAL[key]['qd'] * f, QD_HW)
    if key == 'bin':
        PK.BIN_V, PK.BIN_QD = v, qd
    else:
        PK.BIN_STOW_V, PK.BIN_STOW_QD = v, qd


def grasp_packet(pa):
    """取物封包到控制器時：抓取點／抓取線／經過速度＝min(0.10·倍率, 選位給的可行最高檔)。"""
    if not isinstance(pa, dict) or pa.get('kind', 'cyl') != 'cyl':
        return pa
    fl = pa.get('flow')
    if not isinstance(fl, dict) or fl.get('v_cap') is None:
        return pa
    if GRASP_MODE == 'off':
        return pa
    v_sel = float(fl['v_cap'])
    f = 1.0 if GRASP_MODE == 'f' else decide('grasp', vsel=v_sel / F_VAL['grasp']['v'] - 1.0, extra=dict(v_sel=round(v_sel, 4)))
    vmax = F_VAL['grasp']['v'] * f
    for k in ('v_cap', 'v_line'):
        if fl.get(k) is not None:
            fl[k + '_sel'] = float(fl[k])
            fl[k] = min(float(fl[k]), vmax)
    mo = pa.get('motm')
    if isinstance(mo, dict) and mo.get('v_g') is not None:
        mo['v_g'] = min(float(mo['v_g']), vmax)
    return pa
