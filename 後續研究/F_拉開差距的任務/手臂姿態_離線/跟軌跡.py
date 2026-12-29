#!/usr/bin/env python3
"""全身預測控制，只換「夾爪姿態誤差」的算法：旋轉矩陣的對數（本研究）對 三個角度（傳統，ZYX／XYZ／ZYZ 三種寫法）。
同一個求解器 wgmpc_core.solve、同樣權重、限制、步數；參考＝第 1193 趟（新版、成功）實際走過的夾爪位姿，起點＝當時的實際姿態。
車體與手臂都當成命令立刻生效（只看誤差寫法的影響，不含延遲）。
12/30 看結果前定：看夾爪角度差最大值（真正的轉角）、位置差最大值、關節速度最大值、手臂急動。
用法：跟軌跡.py <寫法 log|ZYX|XYZ|ZYZ> <輸出.json>"""
import json, sys, time, numpy as np
from scipy.spatial.transform import Rotation as Ro
M = '/home/howardchen/masterthesis'; sys.path[:0] = [M + '/src/ammr_wholebody_mpc']
import ammr_wholebody_mpc.wgmpc_core as W
from ammr_wholebody_mpc.wholebody_kinematics import WholeBodyKinematics
K = WholeBodyKinematics.from_urdf_file(M + '/evaluation/models/omni_bot_wholebody_expanded.urdf')
meth, out = sys.argv[1], sys.argv[2]
log_err = W.task_error
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi


def eul(R): return Ro.from_matrix(R).as_euler(meth)            # 大寫＝繞自身軸


def E_inv(R):                                                  # 角速度（世界）→ 三個角度的變化率：用微小轉動數值微分
    a0 = eul(R); J = np.zeros((3, 3)); h = 1e-7
    for i in range(3):
        w = np.zeros(3); w[i] = h
        J[:, i] = wrap(eul(Ro.from_rotvec(w).as_matrix() @ R) - a0) / h
    return J


def e_eul(K, q, Td, tcp, pi_band=1e-5):
    T = K.fk(q, tcp); return np.r_[Td[:3, 3] - T[:3, 3], wrap(eul(Td[:3, :3]) - eul(T[:3, :3]))]


def eH_eul(K, q, Td, tcp, pi_band=1e-5):
    q = np.asarray(q, float); T = K.fk(q, tcp); J = K.jacobian(q, tcp); H = np.zeros((6, 9))
    H[:3] = -J[:3]; H[3:] = -E_inv(T[:3, :3]) @ J[3:]
    return np.r_[Td[:3, 3] - T[:3, 3], wrap(eul(Td[:3, :3]) - eul(T[:3, :3]))], H


if meth != 'log':
    import warnings; warnings.filterwarnings('ignore')
    W.task_error = e_eul; W.task_error_and_jacobian = eH_eul; W.task_error_jacobian = lambda *a, **k: eH_eul(*a, **k)[1]

class Seq:                                                     # 核心原本吃一個固定目標；每個預測步依序各取一個 ⇒ 變成跟軌跡
    def __init__(self, T): self.T, self.i = T, 0
    def next(self): t = self.T[self.i % len(self.T)]; self.i += 1; return t


def seq(f): return lambda K_, q_, Td, *a, **k: f(K_, q_, Td.next(), *a, **k)


W.task_error, W.task_error_and_jacobian = seq(W.task_error), seq(W.task_error_and_jacobian)
L = np.load(M + '/evaluation/runs/m8house_d2_unified_1193/log.npz')['L']
cfg = W.WGMPCConfig(N=10, dt=0.05, v_base_lin=0.26, v_base_ang=0.8, v_arm=1.5, n_sqp=2, eps_abs=1e-5, eps_rel=1e-5, r_tol=1e-3, polish=False, w_s=1e-3)
PICK = sys.argv[3:]
SEG = {'抓門把': (31.0, 39.0), '夾圓柱': (78.0, 88.0), '抓抽屜把手': (119.0, 131.0), '夾筆': (135.0, 145.5)}
res = []
for nm, (a, b) in SEG.items():
    if PICK and nm not in PICK: continue
    i0 = int(np.searchsorted(L[:, 0], a)); idx = np.arange(i0, int(np.searchsorted(L[:, 0], b)) + 5 * 12, 5)
    Q = L[idx, 1:10]; T = np.array([K.fk(q, 'link_tcp') for q in Q]); n = len(Q) - 11
    q, u, U = Q[0].copy(), np.zeros(9), None; rec, nbad, t0 = [], 0, time.time()
    for k in range(n):
        S = Seq(T[k + 1:k + 11])
        r = W.solve(K, q, u, S, cfg, U_warm=U)
        assert S.i % 10 in (0, 1)                              # 最後算預測誤差時多取一次（不影響命令）
        if getattr(r, 'u0', None) is None or not r.ok:
            nbad += 1; u = u + np.clip(-u, -cfg.amax() * .05, cfg.amax() * .05); U = None
        else:
            u = np.asarray(r.u0, float); U = r.U
        q = W.step(q, u, cfg.dt); e = log_err(K, q, T[k + 1], 'link_tcp')
        rec.append(np.r_[np.linalg.norm(e[:3]), np.linalg.norm(e[3:]), u])
    rec = np.array(rec); ua = rec[:, 5:]
    res.append(dict(meth=meth, seg=nm, n=n, pos_mm=float(rec[:, 0].max() * 1e3), ang_deg=float(np.degrees(rec[:, 1].max())), ang_rms=float(np.degrees(np.sqrt((rec[:, 1] ** 2).mean()))),
                    qd_max=float(np.abs(ua).max()), qd_ref=float(np.abs(np.diff(Q[:, 3:], axis=0)).max() / .05), jerk=float(np.sqrt(((np.diff(ua, n=2, axis=0) / .05 ** 2) ** 2).sum(1).mean())), nbad=nbad, ms=(time.time() - t0) / n * 1e3))
    print(json.dumps(res[-1], ensure_ascii=False), flush=True)
json.dump(res, open(out, 'w'), ensure_ascii=False)
