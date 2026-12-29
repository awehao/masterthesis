"""核對三個角度的公式：跟 scipy 比、跟數值微分比。"""
import sys, os, re, math, numpy as np
from scipy.spatial.transform import Rotation as Ro
s=open(os.path.dirname(os.path.abspath(__file__))+'/待裝/新/gmpc_wb_ramp.py').read(); a=s.index('def _eul_batch'); b=s.index('def _pose_jac(X_ref, e, h=1e-7)'); g=dict(np=np,math=math); exec(s[a:b],g)
rng=np.random.default_rng(0); R=Ro.random(500,random_state=1).as_matrix(); Q=(Ro.from_rotvec(rng.normal(0,.05,(500,3)))*Ro.from_matrix(R)).as_matrix()
for k in ('ZYX','XYZ','ZYZ'):
    A=g['_eul_batch'](R,k); S=Ro.from_matrix(R).as_euler(k); d=np.abs((A-S+np.pi)%(2*np.pi)-np.pi).max(); e,G=g['_eul_err_batch'](R,Q,k); h=1e-6; J=np.zeros((500,3,3))
    for i in range(3):
        w=np.zeros(3); w[i]=h; J[:,:,i]=((g['_eul_batch'](Ro.from_rotvec(w).as_matrix()@R,k)-A+np.pi)%(2*np.pi)-np.pi)/h
    m=np.abs(G).max((1,2))<20; print(k,'角度差最大 %.1e'%d,'矩陣差最大 %.1e（%d 組，遠離失效方向的）'%(np.abs(J-G)[m].max(),m.sum()))
