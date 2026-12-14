"""後續研究 A2：手臂動態避障閉迴路小台架（離線，不開 Isaac、不開 ROS）。

同一個住宅任務全身求解核心（gmpc_wb_ramp）、同一個手臂設定點模型（free4 辨識）；
受控對象：底盤照命令積分、手臂照設定點模型逐物理步（plant_phys_step），不含命令管線延遲與輪級動態（台架簡化，須揭露）。
任務：夾爪維持在世界固定目標（例如伸向桌面取物時），底盤參考＝原地。
行人：半徑 0.25 m、高 1.7 m 的直立圓柱，等速直線，不避讓；同時給底盤 CBF（與住宅任務相同的障礙物清單格式）。

用法: python3 bench.py <情境> <速度> <模式 off|cyl> [γ]
情境: side＝從手臂側面正對夾爪走近；pass＝沿車身反向經過、路線離底盤側面 0.15 m（只有伸出的手臂在路線上）
輸出一行 JSON（淨空用連桿點雲精算，不是約束用的包圍盒角點）。
"""
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__)); EV = os.path.dirname(HERE)
sys.path.insert(0, EV); sys.path.insert(0, os.path.join(os.path.dirname(EV), 'src', 'ammr_wholebody_mpc'))
import numpy as np

scen, v_ped, mode = sys.argv[1], float(sys.argv[2]), sys.argv[3]
if len(sys.argv) > 4:
    os.environ['ARM_AVOID_GAMMA'] = sys.argv[4]
import door_motm_grasp_ctrl as GM                                          # noqa: E402
from arm_avoid import arm_obst as AA                                       # noqa: E402
import bottle_s1_geom as G                                                 # noqa: E402

XO, B, C0, S, K = GM.XO, GM.B, GM.C0, GM.S, GM.K
PHYS, NPH = GM.PHYS, GM.NPH
ident = json.load(open(os.path.join(EV, 'results', 'wgmpc_arm_sp_ident_free4.json')))
acfg = C0.make_cfg(ident)
nc = B.nav_cfg()
rc = XO.GR.GMPCConfig(**{f.name: getattr(nc, f.name) for f in XO.dataclasses.fields(nc)})
rc.cmd_ramp_w = (0.4, 0.6) if XO.BASE_RAMP else None
mpc = XO.GR.GMPC(rc)
N, DT = rc.N, rc.dt
R_PED, H_PED = 0.25, 1.7
ARM_PTS = ('link3', 'link4', 'link5', 'link6', 'link_eef', 'uflite_gripper_link', 'uflite_finger1', 'uflite_finger2')
BASE_PTS = ('base_link',)

q = np.r_[0.0, 0.0, 0.0, -1.2, 0.6, 1.2, 0.0, 0.0, 0.0]                    # 底盤原點朝 +x；手臂向右側伸出
s = q[3:] - np.asarray(acfg.arm_model.bias, float) / np.asarray(acfg.arm_model.alpha, float)
T_goal = K.fk(q, 'link_tcp')
p_tcp = T_goal[:3, 3].copy()
if scen == 'side':                                                         # 從右側正對夾爪走近（+y 方向）
    p0, vdir = np.array([p_tcp[0], p_tcp[1] - 1.8]), np.array([0.0, 1.0])
elif scen in ('pass', 'pass2'):                                            # 沿車身反向（−x）經過，路線離底盤右側面 0.15 m（pass2：0.05 m，伸出的夾爪在路線上）
    import door_offline_check_v1 as C
    Tb = C.K.fk(q, 'base_link'); Pb = (Tb[:3, :3] @ C.CL['base_link'].T).T + Tb[:3, 3]
    y_line = float(Pb[:, 1].min()) - (0.15 if scen == 'pass' else 0.05) - R_PED
    p0, vdir = np.array([p_tcp[0] + 2.2, y_line]), np.array([-1.0, 0.0])
else:
    raise SystemExit('情境 side|pass')
T_END = float(os.environ.get('BENCH_T', str(3.6 / max(v_ped, 0.05))))


def ped(t):
    return p0 + vdir * v_ped * t


def clearance(qf, c):
    import door_offline_check_v1 as C
    out = {}
    for n in ARM_PTS + BASE_PTS:
        T = C.K.fk(qf, n)
        P = (T[:3, :3] @ C.CL[n][::3].T).T + T[:3, 3]
        out[n] = float(G.cyl_dist(P, c[0], c[1], 0.0, H_PED, R_PED).min())
    return min(out[n] for n in ARM_PTS), out['base_link'], min(ARM_PTS, key=lambda n: out[n])


u_prev = np.zeros(9)
t, log = 0.0, []
n_fb, n_rows, ms = 0, 0, []
X_ref = [XO.from_xytheta(0.0, 0.0, 0.0)] * (N + 1)
xi_ref = [np.zeros(3)] * (N + 1)
while t < T_END:
    c = ped(t)
    obs = [dict(x=float(c[0]), y=float(c[1]), radius=R_PED, vx=float(vdir[0] * v_ped), vy=float(vdir[1] * v_ped))]
    arm = dict(mode='active', K=K, tcp='link_tcp', q_arm=q[3:], s_arm=s, u_arm_prev=u_prev[3:], model=acfg.arm_model, T_seq=np.array([T_goal] * (N + 1)), w_p=C0.W_NEAR,
               lo=XO.LITE6_SAFE.lower, hi=XO.LITE6_SAFE.upper, tcp_rel_base=False, qp_solver='gi', **B.W_ARM)
    X_now = XO.from_xytheta(*q[:3])
    if mode == 'cyl':
        fn, _ = AA.extra_rows(obs, X_now, q[3:], K)
        if fn is not None:
            arm['extra_rows'] = fn
    w0 = time.perf_counter()
    r = mpc.solve(X_now=X_now, X_ref_win=np.array(X_ref), xi_ref_win=np.array(xi_ref), xi_prev=u_prev[:3], arm=arm, obstacles=obs)
    ms.append((time.perf_counter() - w0) * 1e3)
    ck = r.arm_check or {}
    n_fb += int(ck.get('fallback') is not None)
    n_rows = max(n_rows, int((ck.get('ex') or {}).get('rows', 0)))
    u = np.r_[np.asarray(r.u_opt, float), np.asarray(r.u_arm_seq[0], float)]
    for _ in range(NPH):                                                   # 受控對象：手臂設定點模型逐物理步；底盤照命令（世界積分）
        q, s = S.plant_phys_step(q, s, u, acfg, 1)
    u_prev = u
    t += DT
    da, db, nm = clearance(q, ped(t))
    e = float(np.linalg.norm(K.fk(q, 'link_tcp')[:3, 3] - p_tcp))
    log.append((t, da, db, e, nm, ck.get('fallback'), float(np.hypot(q[0], q[1])), ms[-1], str((ck.get('qp') or {}).get('solver')), (ck.get('fallback_check') or {}).get('verified') if ck.get('fallback') else None))

A = np.array([(x[1], x[2], x[3]) for x in log])
i_a = int(A[:, 0].argmin())
res = dict(scen=scen, v=v_ped, mode=mode, gamma=AA.GAMMA, d_body=AA.D_BODY, T=round(T_END, 1),
           arm_min=round(float(A[:, 0].min()), 4), arm_min_link=log[i_a][4], base_min=round(float(A[:, 1].min()), 4),
           arm_contact_s=round(float((A[:, 0] <= 0.0).sum() * DT), 2), tcp_err_max=round(float(A[:, 2].max()), 4), tcp_err_end=round(float(A[-1, 2]), 4),
           fallback_ticks=n_fb, max_rows=n_rows, solve_ms_med=round(float(np.median(ms)), 1), solve_ms_p95=round(float(np.percentile(ms, 95)), 1),
           base_disp_max=round(max(x[6] for x in log), 3))
np.save(os.path.join(os.path.dirname(EV), '後續研究', 'A_手臂動態避障', '資料', 'A2', f'bench_{scen}_{v_ped}_{mode}_{AA.GAMMA}.npy'), np.array([(x[0], x[1], x[2], x[3]) for x in log]))
from collections import Counter
res['fallback_why'] = dict(Counter(str(x[5]) for x in log if x[5] is not None))
res['ms_by_solver'] = {k_: round(float(np.median([x[7] for x in log if x[8] == k_])), 1) for k_ in set(x[8] for x in log)}
res['ms_fallback_med'] = round(float(np.median([x[7] for x in log if x[5] is not None])), 1) if any(x[5] is not None for x in log) else None
res['slow_ticks_gt50'] = int(sum(x[7] > 50 for x in log))
print(json.dumps(res, ensure_ascii=False))
