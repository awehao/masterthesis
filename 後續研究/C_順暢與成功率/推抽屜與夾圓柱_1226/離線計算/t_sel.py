import sys, math, time, numpy as np
sys.path[:0]=['/tmp/claude-1000/s/234175212920/scratchpad/push/new','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
import drawer_reach as R, drawer_scene as D, cyl_reach_map as M, door_wbopt as W
import drawer_push as DP
W.FINGER_Q=0.012
def one(lab,pose,c,yaw,base,ex):
    D.set_pose(pose[0],pose[1],math.radians(pose[2])); D.set_open(0.2)
    for fl in(False,True):
        Tg=R.grasp_T(np.array(c),math.radians(yaw),fl); g=M.ik(Tg,np.array(base))
        if g is None: print(lab,fl,'夾筆 IK 無'); continue
        Tl=Tg.copy(); Tl[2,3]+=0.05; g2=M.ik(Tl,np.array(base))
        if g2 is None: print(lab,fl,'抬起 IK 無'); continue
        t0=time.perf_counter(); p=DP.select_push(Tl,np.array(base),g2[0],0.2,ex); print(lab,'翻' if fl else '正','%.0f ms'%(1e3*(time.perf_counter()-t0)),p if p else DP.select_push.why)
one('A',(-4.8114,10.3335,92.02),(-4.5493,10.3493,0.4591),-88.19,(-4.121,10.2643,-3.1063),(0.0,1.5))
one('B',(4.8092,10.5624,-87.99),(4.549,10.5505,0.4591),-88.04,(4.0993,10.5347,0.0351),(0.5,1.5))
one('B2',(4.8092,10.5624,-87.99),(4.549,10.5505,0.4591),-88.04,(4.1236,10.5358,0.0351),(0.5,1.5))
