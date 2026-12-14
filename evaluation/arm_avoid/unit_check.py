"""單拍核對：手臂伸向右側、行人從右前方走近夾爪（底盤本體淨空足夠），比較有／無手臂避障列的同一拍解。"""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__)); EV = os.path.dirname(HERE)
sys.path.insert(0, EV); sys.path.insert(0, os.path.join(os.path.dirname(EV), 'src', 'ammr_wholebody_mpc'))
import numpy as np
import door_motm_grasp_ctrl as GM
XO, B, C0 = GM.XO, GM.B, GM.C0
from arm_avoid import arm_obst as AA
import bottle_s1_geom as G

nc = B.nav_cfg()
rc = XO.GR.GMPCConfig(**{f.name: getattr(nc, f.name) for f in XO.dataclasses.fields(nc)})
rc.cmd_ramp_w = (0.4, 0.6) if XO.BASE_RAMP else None
mpc = XO.GR.GMPC(rc)
K = GM.K
N, DT = rc.N, rc.dt
q = np.r_[0.0, 0.0, 0.0, -1.2, 0.6, 1.2, 0.0, 0.0, 0.0]          # 底盤原點朝 +x；手臂轉向右側伸出
s = q[3:].copy()
T0 = K.fk(q, 'link_tcp'); print('TCP', T0[:3, 3].round(3), 'N', N, 'dt', DT)
Ts = np.array([T0] * (N + 1))
X = [XO.from_xytheta(0.0, 0.0, 0.0)] * (N + 1); xi = [np.zeros(3)] * (N + 1)
import json
ident = json.load(open(os.path.join(EV, 'results', 'wgmpc_arm_sp_ident_free4.json')))
acfg = C0.make_cfg(ident)
s = q[3:] - np.asarray(acfg.arm_model.bias, float) / np.asarray(acfg.arm_model.alpha, float)
arm = dict(mode='active', K=K, tcp='link_tcp', q_arm=q[3:], s_arm=s, u_arm_prev=np.zeros(6), model=acfg.arm_model, T_seq=Ts, w_p=C0.W_NEAR,
           lo=XO.LITE6_SAFE.lower, hi=XO.LITE6_SAFE.upper, tcp_rel_base=False, qp_solver='gi', **B.W_ARM)
p_tcp = T0[:3, 3]
for dy, vy in ((-0.45, 0.25), (-0.40, 0.25), (-0.35, 0.25)):
    ped = dict(x=float(p_tcp[0]), y=float(p_tcp[1] + dy), radius=0.25, vx=0.0, vy=vy)   # 行人在夾爪右側 |dy|、朝夾爪走
    for on in ('off', 'box', 'cyl'):
        a_ = dict(arm)
        if on == 'box':
            a_['body_obst'] = AA.body_obst([ped], K)
        elif on == 'cyl':
            a_['extra_rows'] = AA.extra_rows([ped], XO.from_xytheta(0.0, 0.0, 0.0), q[3:], K)[0]
        r = mpc.solve(X_now=XO.from_xytheta(0.0, 0.0, 0.0), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=np.zeros(3), arm=a_, obstacles=[ped])
        ck = r.arm_check or {}
        # 依解出的手臂速度序列前推 1 s，估夾爪到行人柱（在 1 s 後位置）的距離
        qa = q[3:].copy()
        for k in range(N):
            qa = qa + r.u_arm_seq[k] * DT
        P = G.link_world(np.r_[np.asarray(r.u_opt) * N * DT, qa], G.Q_OPEN)
        d1 = min(float(G.cyl_dist(P[n], ped['x'], ped['y'] + vy * N * DT, 0.0, 1.8, 0.25).min()) for n in ('link_eef', 'uflite_gripper_link', 'uflite_finger1', 'uflite_finger2', 'link3', 'link4', 'link5'))
        P0 = G.link_world(q, G.Q_OPEN)
        d0 = min(float(G.cyl_dist(P0[n], ped['x'], ped['y'], 0.0, 1.8, 0.25).min()) for n in ('link_eef', 'uflite_gripper_link', 'uflite_finger1', 'uflite_finger2', 'link3', 'link4', 'link5'))
        print(f"dy={dy:+.2f} 避障={on}  狀態 {r.status} 退回 {ck.get('fallback')} 箱列 {ck.get('ob_rows')} 柱列 {(ck.get('ex') or {}).get('rows')} 貼邊 {(ck.get('ex') or {}).get('bind') or ck.get('ob_bind')}  "
              f"底盤 u={np.round(r.u_opt, 3)} 手臂 u0={np.round(r.u_arm_seq[0], 2)}  現在手臂淨空 {d0:.3f} → 等速 1 s 後 {d1:.3f}")
