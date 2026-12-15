#!/usr/bin/env python3
"""後續研究 B：W-GMPC 權重倍率（包裝住宅任務全身求解核心 GMPC.solve；只在 B_W 有設時由 world_d2_node 在 fork 控制工作程序之前安裝）。
B_W＝'kq,kb,ka,kw'（正數；1,1,1,1＝原權重）：
  kq：底盤追蹤 Q、Qf（越大底盤越貼導航參考）
  kb：底盤命令 R、平順 S（越大底盤越不愛動）
  ka：手臂命令 w_a、平順 w_s（越大手臂越不愛動 ⇒ 伸展多交給底盤）
  kw：姿態引導 w_q（只在呼叫端有給 q_post 時有作用）
只改目標函數權重，限制（速度／加速度／輪級／CBF／淨空）全部不動 ⇒ QP 仍凸、可行域相同。
求解器每次呼叫都重讀 cfg.Q／Qf／R／S（gmpc_wb_ramp.GMPC.solve），所以每次呼叫前換、呼叫後還原即可。"""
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
    if m0 is None:
        return
    orig = GW.GMPC.solve

    def solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=None, arm=None, **kw):
        m = m0
        STATS['calls'] += 1
        if STATS['calls'] in (1, 1000) or STATS['calls'] % 5000 == 0:       # 確認包裝在控制工作程序內生效（印到世界節點紀錄）
            print('[b_weight] pid=%d calls=%d mult=%s stats=%s' % (os.getpid(), STATS['calls'], m, STATS), flush=True)
        c = self.cfg
        sv = (c.Q, c.Qf, c.R, c.S)
        try:
            c.Q, c.Qf = np.asarray(sv[0], float) * m['kq'], np.asarray(sv[1], float) * m['kq']
            c.R, c.S = np.asarray(sv[2], float) * m['kb'], np.asarray(sv[3], float) * m['kb']
            return orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, scaled_arm(arm, m), **kw)
        finally:
            c.Q, c.Qf, c.R, c.S = sv

    solve._b_weight = True
    solve._orig = orig
    GW.GMPC.solve = solve
