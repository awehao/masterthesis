"""推完那一刻 → 關節內插直接轉去車尾盒：淨空夠不夠；不夠的話先抬高退開一點再轉。"""
import sys, math, time, numpy as np
sys.path[:0]=['/tmp/claude-1000/s/234175212920/scratchpad/push/new','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
import drawer_reach as R, drawer_scene as D, cyl_reach_map as M, door_wbopt as W, door_clear_door_fast as CF, door_fast_kin as DFK
import drawer_push as DP, rear_bin as RBIN
from door_wbopt import K
W.FINGER_Q=0.012
qb=np.asarray(RBIN.q_place()[0],float); print('放盒構型',np.round(qb,3))
def cl(b,q):
    c=CF.clear_door_fast(np.r_[b,q,math.radians(85.0)],M._T_WH0); return [1e3*float(c[k]) for k in('env','base','self')],c['who']['env']
def one(lab,pose,c,yaw,base,ex):
    D.set_pose(pose[0],pose[1],math.radians(pose[2])); D.set_open(0.2)
    for fl in(False,True):
        Tg=R.grasp_T(np.array(c),math.radians(yaw),fl); Tl=Tg.copy(); Tl[2,3]+=0.05; g2=M.ik(Tl,np.array(base))
        if g2 is None: continue
        p=DP.select_push(Tl,np.array(base),g2[0],0.2,ex)
        if p is None: continue
        P=DP.PushPath(Tl,np.array(base),p); prev=np.asarray(g2[0],float)
        for t in np.linspace(0,P.To+P.Tp,30):
            q,r,sm=DFK.ik_closure_fc(P.tcp(t),P.base(t),prev); q=prev+((np.asarray(q,float)-prev+math.pi)%(2*math.pi)-math.pi); prev=q
        b=P.base(1e9); D.set_open(0.004); q=(prev+math.pi)%(2*math.pi)-math.pi
        for mode in('直接','先抬'):
            q0=q.copy(); m=[]
            if mode=='先抬':
                for u in np.linspace(0,1,6)[1:]:
                    T=P.tcp(1e9).copy(); T[2,3]+=0.17*DP.mj(u); T[:2,3]+=0.04*DP.mj(u)*P.pu; q1,r,sm=DFK.ik_closure_fc(T,b,q0); q0=q0+((np.asarray(q1,float)-q0+math.pi)%(2*math.pi)-math.pi); m.append(cl(b,q0))
            for u in np.linspace(0,1,25): m.append(cl(b,(1-u)*q0+u*qb))
            A=np.array([x[0] for x in m]); print(lab,'翻' if fl else '正',mode,'關節位移最大 %.2f'%np.abs(qb-q0).max(),'最小 env %.0f(%s) 底盤 %.0f 自碰 %.1f @%d/%d'%(A[:,0].min(),m[int(A[:,0].argmin())][1],A[:,1].min(),A[:,2].min(),int(A[:,2].argmin()),len(m)),'起點 q',np.round(q0,2),'TCP(底盤系)',np.round((np.linalg.inv(K.fk(np.r_[0,0,0,q0*0],'base_link')) if False else K.fk(np.r_[0,0,0,q0],'link_tcp'))[:3,3],3))
one('A',(-4.8114,10.3335,92.02),(-4.5493,10.3493,0.4591),-88.19,(-4.121,10.2643,-3.1063),(0.0,1.5))
one('B',(4.8092,10.5624,-87.99),(4.549,10.5505,0.4591),-88.04,(4.0993,10.5347,0.0351),(0.5,1.5))
