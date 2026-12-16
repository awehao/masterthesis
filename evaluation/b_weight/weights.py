#!/usr/bin/env python3
"""後續研究 B：W-GMPC 權重倍率（包裝住宅任務全身求解核心 GMPC.solve；只在 B_W 有設時由 world_d2_node 在 fork 控制工作程序之前安裝）。
B_W＝'kq,kb,ka,kw'（正數；1,1,1,1＝原權重）：
  kq：底盤追蹤 Q、Qf（越大底盤越貼導航參考）
  kb：底盤命令 R、平順 S（越大底盤越不愛動）
  ka：手臂命令 w_a、平順 w_s（越大手臂越不愛動 ⇒ 伸展多交給底盤）
  kw：姿態引導 w_q（只在呼叫端有給 q_post 時有作用）
只改目標函數權重，限制（速度／加速度／輪級／CBF／淨空）全部不動 ⇒ QP 仍凸、可行域相同。
求解器每次呼叫都重讀 cfg.Q／Qf／R／S（gmpc_wb_ramp.GMPC.solve），所以每次呼叫前換、呼叫後還原即可。

段落策略 B_W_POLICY＝'drive=kq,kb,ka,kw;reach=…;carry=…'（缺的組＝B_W 或 1,1,1,1）：
  依控制器目前段落分組換倍率（工作程序每拍把模式／段落寫進 CTX；door_ahead_exec），換組時在對數空間 RAMP_CALLS 次呼叫（約 0.5 s）內線性過渡。
  drive：穿門 DRIVE、取物 RETURN（手臂保持，只有 kq、kb 有作用）
  reach：取物 APPROACH／展開／對齊＋閉爪、確認、抬起、確認抬起（夾取段）
  carry：放盒（BIN_*）與持物（CARRY）
  其餘段落（開門、抽屜…）＝預設組。"""
import os

import numpy as np

KEYS = ('kq', 'kb', 'ka', 'kw')
LO, HI = 0.1, 10.0                                                    # 倍率夾在 [0.1, 10]


def parse(s):
    v = [float(x) for x in str(s).split(',')]
    if len(v) != len(KEYS):
        raise ValueError('B_W 要 %d 個倍率（%s）：%r' % (len(KEYS), ','.join(KEYS), s))
    return {k: float(np.clip(x, LO, HI)) for k, x in zip(KEYS, v)}


MULT = parse(os.environ['B_W']) if os.environ.get('B_W') else None
STATS = dict(calls=0, arm_active=0, wq=0)
CTX = dict(mode=None, phase=None)                                     # 工作程序每拍寫入（段落策略用）
RAMP_CALLS = int(os.environ.get('B_W_RAMP', '10'))
ONCE = os.environ.get('B_W_ONCE', '0') == '1'                       # 12/15 更正：手臂作用模式時 GMPC.solve 會遞迴呼叫 self.solve（底盤保持解＋耦合問題），原包裝每層都再乘一次
                                                                     # ⇒ 作用模式（取物 APPROACH～VERIFY、CARRY、收臂）實際倍率＝名目²，保持模式（穿門 DRIVE）＝名目。
                                                                     # B_W_ONCE=1：只在最外層套一次（內層沿用已縮放的 cfg 與 arm）、排程只按外層呼叫前進。預設 0＝12/15 搜尋用的原語意（勿中途改）。
_DEPTH = [0]
RL_ON = bool(os.environ.get('RL_LOG') or os.environ.get('RL_POLICY'))   # 強化學習執行端（rl_actor.py）：倍率由策略給；語意固定 B_W_ONCE
if RL_ON:
    ONCE = True
GROUPS = ('drive', 'reach', 'carry')


def parse_policy(s):
    P = {}
    for it in str(s).split(';'):
        it = it.strip()
        if not it:
            continue
        g, v = it.split('=', 1)
        if g.strip() not in GROUPS:
            raise ValueError('B_W_POLICY 組名要是 %s：%r' % (GROUPS, g))
        P[g.strip()] = parse(v)
    return P


POLICY = parse_policy(os.environ['B_W_POLICY']) if os.environ.get('B_W_POLICY') else None


OBJ_ONLY = os.environ.get('B_W_OBJ_ONLY', '0') == '1'               # 12/16 分任務查表：reach／carry 只在夾物品（圓柱 cyl、筆 marker）時套；抓把手（抽屜把手、回程門把）
                                                                     # 用同一取物控制器、段落名相同，預設語意會被當成 reach ⇒ 套到茶几調的倍率（開門段實測 F 抓門把 0/6）。CTX['obj'] 由 door_ahead_exec 每拍寫入。預設 0＝原語意。


def group_of(mode, phase):
    ph = str(phase or '')
    if ph in ('DRIVE', 'RETURN'):
        return 'drive'
    if OBJ_ONLY and CTX.get('obj') not in ('cyl', 'marker'):
        return None
    if mode == 'pick' and (ph in ('APPROACH', 'UNFOLD', 'ALIGN', 'CLOSE', 'CONFIRM', 'LIFT', 'VERIFY')):
        return 'reach'
    if mode == 'pick' and (ph.startswith('BIN_') or ph == 'CARRY'):
        return 'carry'
    return None


class _Sched:
    """段落策略的倍率排程：換組 ⇒ 對數空間 RAMP_CALLS 次呼叫內線性過渡。"""
    def __init__(self, P, base):
        self.P, self.base = P, base
        self.g, self.cur, self.frm, self.k = 'init', None, None, 0

    def target(self, g):
        return self.P.get(g) or self.base

    def __call__(self):
        g = group_of(CTX.get('mode'), CTX.get('phase'))
        tg = self.target(g)
        if self.cur is None:
            self.cur, self.g = dict(tg), g
            return self.cur
        if g != self.g:
            self.g, self.frm, self.k = g, dict(self.cur), 0
            STATS['switch'] = STATS.get('switch', 0) + 1
        if self.frm is not None:
            self.k += 1
            a = min(1.0, self.k / max(RAMP_CALLS, 1))
            self.cur = {k: float(np.exp((1 - a) * np.log(self.frm[k]) + a * np.log(tg[k]))) for k in KEYS}
            if a >= 1.0:
                self.frm = None
        else:
            self.cur = dict(tg)
        return self.cur


def scaled_arm(arm, m):
    if arm is None or arm.get('mode') != 'active':
        return arm
    a = dict(arm)
    for k_ in ('w_a', 'w_s'):
        if k_ in a:
            a[k_] = float(a[k_]) * m['ka']
    if a.get('q_post') is not None and float(a.get('w_q', 0.0)) > 0.0:
        a['w_q'] = float(a['w_q']) * m['kw']
        STATS['wq'] += 1
    STATS['arm_active'] += 1
    return a


def install(mult=None):
    import gmpc_wb_ramp as GW
    if getattr(GW.GMPC.solve, '_b_weight', False):
        return
    m0 = mult or MULT
    if m0 is None and POLICY is None and not RL_ON:
        return
    sched = None if POLICY is None else _Sched(POLICY, m0 or dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0))
    actor = None
    if RL_ON:
        import rl_actor as _RA
        actor = _RA.Actor(CTX)
    orig = GW.GMPC.solve

    def solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=None, arm=None, **kw):
        if ONCE and _DEPTH[0] > 0:                                    # 內層（底盤保持解、耦合問題）：cfg 與 arm 已在外層縮放過
            STATS['inner'] = STATS.get('inner', 0) + 1
            return orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, **kw)
        m = actor(X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, group_of) if actor is not None else (m0 if sched is None else sched())
        STATS['calls'] += 1
        if STATS['calls'] in (1, 1000) or STATS['calls'] % 5000 == 0:       # 確認包裝在控制工作程序內生效（印到世界節點紀錄）
            print('[b_weight] pid=%d calls=%d mult=%s ctx=%s stats=%s' % (os.getpid(), STATS['calls'], {k: round(v, 3) for k, v in m.items()}, CTX, STATS), flush=True)
        c = self.cfg
        sv = (c.Q, c.Qf, c.R, c.S)
        try:
            c.Q, c.Qf = np.asarray(sv[0], float) * m['kq'], np.asarray(sv[1], float) * m['kq']
            c.R, c.S = np.asarray(sv[2], float) * m['kb'], np.asarray(sv[3], float) * m['kb']
            _DEPTH[0] += 1
            try:
                return orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, scaled_arm(arm, m), **kw)
            finally:
                _DEPTH[0] -= 1
        finally:
            c.Q, c.Qf, c.R, c.S = sv

    solve._b_weight = True
    solve._orig = orig
    GW.GMPC.solve = solve
