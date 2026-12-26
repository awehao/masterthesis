import sys, os, numpy as np
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
import door_wbopt as W
import door_clear_door_fast as CF
from door_wbopt import K
q=np.r_[0,0,0,0.0,0.3,0.9,0.0,0.6,0.0]
names=['link5','link6','link_eef','uflite_gripper_link','uflite_finger1','uflite_finger2','camera_link']
Tt=np.linalg.inv(K.fk(q,'link_tcp'))
print('ARM_LINKS',W.DOC.ARM_LINKS,'RB',W.DOC.RB,'THR',W.THR)
for n in W.DOC.ARM_LINKS:
    if n not in W.DOC.CL: continue
    P=np.asarray(W.DOC.CL[n]); T=Tt@K.fk(q,n); X=(T[:3,:3]@P.T).T+T[:3,3]
    print('%-22s 點 %5d  x %6.1f…%6.1f  y %6.1f…%6.1f  z %6.1f…%6.1f mm（TCP 座標）'%(n,len(P),*[v for a in range(3) for v in (1e3*X[:,a].min(),1e3*X[:,a].max())]))
    if n in('uflite_gripper_link','link_eef','link6'):
        for z0 in range(-160,1,10):
            m=(X[:,2]>=z0/1e3)&(X[:,2]<(z0+10)/1e3)
            if m.any(): print('      z %4d…%4d: y %6.1f…%6.1f  x %6.1f…%6.1f'%(z0,z0+10,1e3*X[m,1].min(),1e3*X[m,1].max(),1e3*X[m,0].min(),1e3*X[m,0].max()))
