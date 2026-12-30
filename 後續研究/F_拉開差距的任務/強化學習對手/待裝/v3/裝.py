#!/usr/bin/env python3
"""把門扇角度交給強化學習對手的策略（只在 RL_BASE 有設時有作用）。用法：裝.py <evaluation 資料夾>；Isaac 沒在跑時才裝。"""
import os, shutil, sys
E = sys.argv[1].rstrip('/') + '/'; H = os.path.dirname(os.path.abspath(__file__)) + '/'


def ed(f, prs):
    s = open(E + f).read()
    for a, b, n in prs:
        assert s.count(a) == n, (f, s.count(a), a[:80]); s = s.replace(a, b)
    open(E + f, 'w').write(s)


SV = "            r = mpc.solve(X_now=XO.from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs)\n"
PH = "            arm['leaf_phi'] = getattr(self, 'phi_now', None)          # 只有強化學習對手會讀（門扇角度）\n"
ed('door_pick_ctrl.py', [(SV, PH + SV, 2)]); ed('door_pass_ctrl.py', [(SV, PH + SV, 1)]); ed('door_motm_grasp_ctrl.py', [(SV, PH + SV, 1)])
a = "            r = self.mpc.solve(X_now=from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs_)\n"
ed('door_open_exec_ctrl.py', [(a, "            arm['leaf_phi'] = float(phi_meas)                          # 只有強化學習對手會讀（門扇角度）\n" + a, 1)])
ed('holistic_qp.py', [("dt, mpc.__dict__.setdefault('_rl_st', {}))", "dt, mpc.__dict__.setdefault('_rl_st', {}), phi=arm.get('leaf_phi'))", 1)])
shutil.copy(H + 'rl_base.py', E + 'rl_base.py'); print('裝好')
