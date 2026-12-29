#!/usr/bin/env python3
"""把控制器用的手臂運動鏈存成 npz 給訓練環境（訓練用的虛擬環境沒有 ROS 套件）。用法：存鏈.py <輸出.npz>"""
import sys, numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import door_pass_ctrl as P, gmpc_wb_ramp as GR
c = GR.FastChain.of(P.K, 'link_tcp')
rng = np.random.default_rng(0); q = rng.uniform(-2, 2, (20, 9)); T, J = c.fk_jac_batch(q)
np.savez(sys.argv[1], O=np.array([s[0] for s in c.steps]), ax=np.array([s[1] for s in c.steps]), pri=np.array([s[3] == 'prismatic' for s in c.steps]), tail=c.tail, q=q, T=T, J=J)
