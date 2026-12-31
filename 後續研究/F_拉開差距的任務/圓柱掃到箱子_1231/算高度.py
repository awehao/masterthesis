"""放盒途中圓柱底、夾爪離地多高（用過去 156 趟夾起圓柱那一刻的真實手臂姿勢）。"""
import json,os,sys,numpy as np,time
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import door_clear_door_fast as CF, door_wbopt as WB, rear_bin as RB
K,DOC=WB.K,WB.DOC
Q=[np.array(q[3][3:]) for q in json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'起始姿勢_156趟.json')))]; rng=np.random.default_rng(0)
QT=RB.q_place()[0]; G=[n for n in DOC.ARM_LINKS if any(k in n for k in('finger','grip','link6','link5'))]
CL={n:np.asarray(DOC.CL[n])[::max(1,len(DOC.CL[n])//150)] for n in G}
a=np.linspace(0,2*np.pi,8,endpoint=False); CY=np.array([[.015*np.cos(x),.015*np.sin(x),z] for x in a for z in(-.1,-.05,0,.05,.1)])+[0,0,.006]
U=np.linspace(0,1,31)
def low(q0,d,shape,R=.34):
    T0=K.fk(np.r_[0,0,0,q0],'link_tcp'); Pc=(T0[:3,:3].T@CY.T).T   # 圓柱在 TCP 座標（抬起時直立）
    zc=[];zg=[]
    for u in U:
        q=(1-u)*q0+u*QT+shape(u)*d; T=K.fk(np.r_[0,0,0,q],'link_tcp'); P=(T[:3,:3]@Pc.T).T+T[:3,3]; m=np.hypot(P[:,0],P[:,1])>R
        zc.append(P[m,2].min() if m.any() else 9)
        TT=CF.fk_all(np.r_[0,0,0,q],G); W=np.vstack([(TT[n][:3,:3]@CL[n].T).T+TT[n][:3,3] for n in G]); m=np.hypot(W[:,0],W[:,1])>R; zg.append(W[m,2].min() if m.any() else 9)
    return np.array(zc),np.array(zg)
def sc(q0,d,shape): return min(min(RB._self_and_bin((1-u)*q0+u*QT+shape(u)*d)) for u in U[2:-1:2])
s0=lambda u:np.sin(np.pi*u)**2
if __name__=='__main__':
    t=time.time(); r=[]
    for q in Q[::4]:
        zc,zg=low(q,np.zeros(6),s0); r.append((zc.min(),U[zc.argmin()],zg.min(),U[zg.argmin()]))
    r=np.array(r); print('現在：圓柱最低 中位 %.3f 最小 %.3f（u=%.2f）；夾爪腕部最低 中位 %.3f 最小 %.3f'%(np.median(r[:,0]),r[:,0].min(),np.median(r[:,1]),np.median(r[:,2]),r[:,2].min()),time.time()-t)
    zc,zg=low(Q[0],np.zeros(6),s0); print(np.round(zc,3).tolist()); print(np.round(zg,3).tolist()); print(G)
    t=time.time(); print('淨空',[round(sc(q,np.zeros(6),s0),3) for q in Q[::20]],time.time()-t)
