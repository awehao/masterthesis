# 重算快速模擬的「門扇看得到」條件：最近距離 0.4 / 0.28 / 0.2 m，用紀錄的車與手臂姿勢（5 Hz）
import sys, math, numpy as np, os
os.chdir('/home/howardchen/masterthesis/evaluation')
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_dry','/home/howardchen/masterthesis/evaluation/motm_b']
import door_exit_ctrl as XE, wrist_v0_capture as W0
K=XE.K; Kc=np.array([[465.6,0,320.],[0,465.6,240.],[0,0,1.]])
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
def vis(q, phi, zmin):
    Ti=np.linalg.inv(K.fk(q, W0.OPT)); u_=np.array([math.cos(-phi),math.sin(-phi)])
    for rr in (0.35,0.75):
        pc=np.array([(Ti@np.r_[rr*u_[0],rr*u_[1],z_,1.0])[:3] for z_ in (0.4,0.6,0.8,1.0,1.2,1.4,1.6)]); pc=pc[(pc[:,2]>=zmin)&(pc[:,2]<=3.0)]
        uv=(Kc@(pc/pc[:,2:]).T).T if len(pc) else np.zeros((0,3))
        if not ((uv[:,0]>5)&(uv[:,0]<635)&(uv[:,1]>5)&(uv[:,1]<475)).any(): return False
    return True
for tag in sys.argv[1:]:
    r=np.load(D+tag+'_d2w.npz',allow_pickle=True)['rows']; T=r[:,0]
    sup=open(D+tag+'.sup.log',errors='ignore').read()
    import re
    m=re.search(r'\{"t": ([0-9.]+), "what": "door_close_seek"',sup); t0=float(m.group(1)) if m else T[-1]-60
    m=re.search(r'\{"t": ([0-9.]+), "what": "door_leaf_vision"',sup); tv=float(m.group(1)) if m else None
    m=re.search(r'\{"t": ([0-9.]+), "what": "door_leaf_not_seen"',sup); tn=float(m.group(1)) if m else None
    t1=tv or tn or T[-1]
    ts=np.arange(t0,t1,0.2); idx=np.searchsorted(T,ts).clip(0,len(T)-1)
    out=[]
    for z in (0.4,0.28,0.2):
        v=np.array([vis(r[k,1:10].astype(float),float(r[k,10]),z) for k in idx])
        seg=[]; s=None
        for a,b in zip(ts,v):
            if b and s is None: s=a
            if not b and s is not None: seg.append((round(s,1),round(a,1))); s=None
        if s is not None: seg.append((round(s,1),round(t1,1)))
        out.append((z,int(v.sum()),seg[-6:]))
    k=idx[-1]
    print(tag,'seek',t0,'vision',tv,'not_seen',tn,'pose at end',np.round(r[k,1:4].astype(float),3).tolist())
    for o in out: print('   zmin %.2f visible samples %d segments %s'%o)
