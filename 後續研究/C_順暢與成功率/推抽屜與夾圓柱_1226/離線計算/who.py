import sys, os, math, numpy as np
sys.argv=['x']; exec(open('/tmp/claude-1000/s/234175212920/scratchpad/push/reach.py').read().split("t0=time.time()")[0])
import door_clear_door_fast as CF
from door_wbopt import K
for p,z,d in((0.489,0.46,0.30),(0.36,0.46,0.38),(0.30,0.46,0.42),(0.262,0.46,0.46),(0.256,0.46,0.46),(0.256,0.47,0.46),(0.256,0.45,0.46)):
    for fl in(False,True):
        b=np.r_[o+(p+d)*pu, yf]; T=tcp(p,0.0,z,fl); g=M.ik(T,b); qo=min(0.2,max(0.0,p-SH-BAR))
        if g is None: print(p,z,d,fl,'無 IK'); continue
        D.set_open(qo); c=CF.clear_door_fast(np.r_[b,g[0],math.radians(85.0)],M._T_WH0)
        Tn=K.fk(np.r_[b,g[0]],'uflite_gripper_link'); P=(Tn[:3,:3]@np.asarray(W.DOC.CL['uflite_gripper_link']).T).T+Tn[:3,3]; pp=(P[:,:2]-o)@pu; m=np.abs(P[:,2]-0.5125)<0.013
        print('p %.3f 開 %.3f d %.2f %s env %.1f %s base %.0f self %.0f | 外殼最前 %.4f（橫桿高度處 %.4f） 橫桿外緣 %.4f 立柱前緣 %.4f'%(p,qo,d,'翻' if fl else '正',1e3*c['env'],c['who'],1e3*c['base'],1e3*c['self'],pp.min(),pp[m].min() if m.any() else 9,0.223+qo,0.21+qo))
