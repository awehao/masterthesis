"""推完 → 先抬高退開、再轉去車尾盒（兩段最小急動疊加）：重疊多少還安全。底盤當作不動（最保守）。"""
import sys, math, time, numpy as np
sys.path[:0]=['/tmp/claude-1000/s/234175212920/scratchpad/push/new','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
import drawer_reach as R, drawer_scene as D, cyl_reach_map as M, door_wbopt as W, door_clear_door_fast as CF, door_fast_kin as DFK
import drawer_push as DP, rear_bin as RBIN
W.FINGER_Q=0.0037
qb=np.asarray(RBIN.q_place()[0],float)
def cl(b,q):
    c=CF.clear_door_fast(np.r_[b,q,math.radians(85.0)],M._T_WH0); return [1e3*float(c[k]) for k in('env','base','self')],c['who']['env']
def one(lab,pose,c,yaw,base,ex,fl):
    D.set_pose(pose[0],pose[1],math.radians(pose[2])); D.set_open(0.2)
    Tg=R.grasp_T(np.array(c),math.radians(yaw),fl); Tl=Tg.copy(); Tl[2,3]+=0.05; g2=M.ik(Tl,np.array(base))
    p=DP.select_push(Tl,np.array(base),g2[0],0.2,ex); P=DP.PushPath(Tl,np.array(base),p); prev=np.asarray(g2[0],float); print(lab,p)
    for t in np.linspace(0,P.To+P.Tp,30):
        q,r,sm=DFK.ik_closure_fc(P.tcp(t),P.base(t),prev); prev=prev+((np.asarray(q,float)-prev+math.pi)%(2*math.pi)-math.pi)
    b=P.base(1e9); D.set_open(0.004); q0=prev.copy()
    for dz,back in((0.17,0.04),(0.17,0.08),(0.14,0.06),(0.20,0.06)):
        T=P.tcp(1e9).copy(); T[2,3]+=dz; T[:2,3]+=back*P.pu; qu,r,sm=DFK.ik_closure_fc(T,b,q0); qu=q0+((np.asarray(qu,float)-q0+math.pi)%(2*math.pi)-math.pi)
        if r>1e-4: print('  抬',dz,back,'IK 無'); continue
        T1=max(0.8,1.875*np.abs(qu-q0).max()/0.9); T2=1.875*np.abs(qb-qu).max()/1.2
        for f in(0.4,0.55,0.7,1.0):
            lag=f*T1; Tt=lag+T2; m=[cl(b,q0+DP.mj(t/T1)*(qu-q0)+DP.mj((t-lag)/T2)*(qb-qu)) for t in np.linspace(0,Tt,40)]; A=np.array([x[0] for x in m]); i=int(A[:,0].argmin())
            q=np.array([q0+DP.mj(t/T1)*(qu-q0)+DP.mj((t-lag)/T2)*(qb-qu) for t in np.linspace(0,Tt,200)]); vm=np.abs(np.diff(q,axis=0)).max()/(Tt/199)
            print('  抬 %.2f 退 %.2f 重疊點 %.2f：T1 %.2f T2 %.2f 全長 %.2f | env %.0f (%s @%.1f s) 自碰 %.1f 底盤 %.0f 關節最快 %.2f'%(dz,back,f,T1,T2,Tt,A[i,0],m[i][1],np.linspace(0,Tt,40)[i],A[:,2].min(),A[:,1].min(),vm))
one('A',(-4.8114,10.3335,92.02),(-4.5493,10.3493,0.4591),-88.19,(-4.121,10.2643,-3.1063),(0.0,1.5),True)
one('B',(4.8092,10.5624,-87.99),(4.549,10.5505,0.4591),-88.04,(4.0993,10.5347,0.0351),(0.5,1.5),False)
