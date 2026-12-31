"""找讓圓柱底保持 0.555 m 以上的最小修正（隨機試 2100 組）。"""
from 算高度 import *
from multiprocessing import Pool
sh={'sin2':lambda u:np.sin(np.pi*u)**2,'early':lambda u:np.sin(np.pi*u**0.7)**2,'sin':lambda u:np.sin(np.pi*u)}
S=Q[::13]
def cyl(q0,d,shape,R=.34):
    T0=K.fk(np.r_[0,0,0,q0],'link_tcp'); Pc=(T0[:3,:3].T@CY.T).T; v=[]
    for u in U:
        T=K.fk(np.r_[0,0,0,(1-u)*q0+u*QT+shape(u)*d],'link_tcp'); P=(T[:3,:3]@Pc.T).T+T[:3,3]; m=np.hypot(P[:,0],P[:,1])>R
        if m.any(): v.append((u,P[m,2].min()))
    v=np.array(v); return v[v[:,0]>=.12,1].min()
def f(a):
    n,d=a; d=np.array(d); return n,d,min(cyl(q,d,sh[n]) for q in S[:6])
if __name__=='__main__':
    rng=np.random.default_rng(1); C=[]
    for n in sh:
        for _ in range(700): C.append((n,[0,rng.uniform(-.7,.3),rng.uniform(-.7,.7),0,rng.uniform(-.6,.6),0]))
    with Pool(2) as p: R=p.map(f,C,chunksize=20)
    ok=sorted([(float(np.abs(d).max()+.3*np.abs(d).sum()),n,d,z) for n,d,z in R if z>=.555],key=lambda a:a[0])
    print(len(ok)); 
    k=0
    for c,n,d,z in ok[:60]:
        cl=min(sc(q,d,sh[n]) for q in S[:6])
        if cl<.0095: continue
        zz=[cyl(q,d,sh[n]) for q in S]; print(n,np.round(d,2).tolist(),'最低 %.3f 全部 %.3f 淨空 %.3f'%(z,min(zz),cl)); k+=1
        if k>=10: break
