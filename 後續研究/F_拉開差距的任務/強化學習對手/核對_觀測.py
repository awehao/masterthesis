#!/usr/bin/env python3
"""線上版（numpy）跟訓練環境（torch）的觀測、出招逐項對。分兩步：先用訓練的虛擬環境存 torch 的，再用系統 python 對。
核對_觀測.py 存 <pt> <mode> <暫存.npz> [v2] [門扇]；核對_觀測.py 對 <policy.npz> <暫存.npz> [rl_base.py 所在資料夾，預設 evaluation]"""
import sys, numpy as np
H = __file__.rsplit('/', 1)[0] if '/' in __file__ else '.'
if sys.argv[1] == '存':
    import torch; torch.set_num_threads(1); sys.path.insert(0, H); from 環境 import *
    import torch.nn as nn
    e = Env(H + '/軌跡.npz', H + '/鏈.npz', 64, 'cpu', 5, mode=sys.argv[3], v2=int(sys.argv[5] or 0) if len(sys.argv) > 5 else 0, leaf=int(sys.argv[6]) if len(sys.argv) > 6 else 0); e.drop = 0.0; h = 256; no = e.nobs
    pi = nn.Sequential(nn.Linear(no, h), nn.LayerNorm(h), nn.ReLU(), nn.Linear(h, h), nn.LayerNorm(h), nn.ReLU(), nn.Linear(h, h), nn.ReLU(), nn.Linear(h, 6)); pi.load_state_dict(torch.load(sys.argv[2], map_location='cpu')); R = {k: [] for k in ('q', 'va', 'ub', 'T', 'X', 'o', 'obs', 'a', 'ray0', 'nav', 'phi')}
    with torch.no_grad():
        o = e.obs()
        for i in range(60):
            a = torch.tanh(pi(o)[:, :3])
            if i % 10 == 9:
                T = torch.stack([e.ref(k)[0] for k in range(21)], 1); X = torch.stack([e.ref(k)[1][:, :3] for k in range(21)], 1)
                for k, v in dict(q=e.S['q'], va=e.S['va'], ub=e.S['ub'], T=T, X=X, o=e.S['o'], obs=o, a=a, ray0=e._ray2, nav=e.nav(), phi=torch.where(e.leaf_phi()[1], e.leaf_phi()[0], torch.full((e.B,), float('nan')))).items(): R[k].append(v.clone().numpy())
            r, d, en, _ = e.step(a); o = e.obs()
    np.savez(sys.argv[4], **{k: np.concatenate(v) for k, v in R.items()})
else:
    M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', M + 'src/ammr_wholebody_mpc']; sys.path[:0] = sys.argv[4:5]; import rl_base as B, door_pass_ctrl as P
    pol = B.Policy(sys.argv[2]); z = np.load(sys.argv[3]); eo, ea, en = [], [], []
    for i in range(len(z['q'])):
        T = np.tile(np.eye(4), (21, 1, 1)); T[:, :3] = z['T'][i]; ob = [dict(x=a[0], y=a[1], radius=a[2]) for a in z['o'][i] if a[0] < 500]; q = z['q'][i].astype(float); X = z['X'][i].astype(float)
        ob = [dict(a, radius=.17 if a['radius'] < .17 else a['radius'] + .08) for a in ob] if pol.v2 else ob; vv = [dict(a, vx=c[3], vy=c[4]) for a, c in zip(ob, [c for c in z['o'][i] if c[0] < 500])]; lf = B.leaf_pts(None if np.isnan(z['phi'][i]) else float(z['phi'][i])) if getattr(pol, 'v3', False) else []; ob, vv = ob + lf, vv + lf; ry = B.rays(q, ob); rv = B.ray_v(q, vv) if pol.v2 else 0; o = B.observe(P.K, 'link_tcp', q, z['va'][i], z['ub'][i], T, X, ry, ry - rv / 10 if pol.v2 else z['ray0'][i]); eo.append(np.abs(o - z['obs'][i])); ea.append(np.abs(pol(o) - z['a'][i])); en.append(np.abs(B.nav_v(q, X[0], X[1], .05) - z['nav'][i]))
    eo = np.array(eo); print('觀測差最大 %.1e（第 %d 項）' % (eo.max(), eo.max(0).argmax()), '出招差最大 %.1e' % np.max(ea), '導航速度差最大 %.1e' % np.max(en), '共', len(eo), '個狀態')
