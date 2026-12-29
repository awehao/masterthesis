#!/usr/bin/env python3
"""把強化學習對手接進 holistic_qp.py（開關 RL_BASE，預設空＝關）。沒有批次在跑時才執行。"""
import os, shutil
H = os.path.dirname(os.path.abspath(__file__)); M = '/home/howardchen/masterthesis/evaluation/'
p = M + 'holistic_qp.py'; s = open(p).read(); assert 'RL_BASE' not in s


def rep(a, b):
    global s
    assert s.count(a) == 1, (s.count(a), a[:80]); s = s.replace(a, b)


rep("RHO_I, RHO_S, XI_D = 0.9, 0.1, 1.0", "RL_BASE = os.environ.get('RL_BASE', '')                       # 12/30 強化學習對手：底盤速度由訓練好的策略決定、手臂沿用本檔的反解（rl_base.py；預設空＝關）\nRHO_I, RHO_S, XI_D = 0.9, 0.1, 1.0")
rep("    # 手臂框：速度框 ∩ 加速度框 ∩ 設定點限位 ∩ 關節速度阻尼（實測角）\n", """    if RL_BASE and not rel:                                          # 強化學習對手：底盤由策略給，套同一組速度／加速度框與輪級限制
        import rl_base as _RL
        Xr_ = np.array([[X_[0, 2], X_[1, 2], _yaw(X_)] for X_ in np.asarray(X_ref_win, float)])
        v_ = hst.get('v')
        u_rl = _RL.act(Kk, tcp, qf, np.asarray(arm['u_arm_prev'] if v_ is None else v_, float), up_b, T_seq, Xr_, obstacles, lb_b, ub_b, dt, mpc.__dict__.setdefault('_rl_st', {}))
        Wm_ = GR.wheel_matrix(cfg)
        dw_ = float(np.abs(Wm_ @ (u_rl - up_b)).max()) / float(cfg.wheel_radius); la_ = 0.95 * float(cfg.wheel_a_max) * dt
        if dw_ > la_ > 0:
            u_rl = up_b + (u_rl - up_b) * (la_ / dw_)
        wm_ = float(np.abs(GR.wheel_speeds(u_rl, cfg)).max())
        if wm_ > float(cfg.wheel_w_max) > 0:
            u_rl = u_rl * (float(cfg.wheel_w_max) / wm_)
        lb_b = ub_b = u_rl
    # 手臂框：速度框 ∩ 加速度框 ∩ 設定點限位 ∩ 關節速度阻尼（實測角）
""")
open(p, 'w').write(s); shutil.copy(H + '/rl_base.py', M + 'rl_base.py'); print('裝好')
