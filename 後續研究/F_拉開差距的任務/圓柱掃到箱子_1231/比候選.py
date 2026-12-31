"""三個候選修正在 156 個起始姿勢上的高度、淨空、關節極限、速度、急動。"""
from 找修正 import *
def g(a):
    q,d=a; d=np.array(d); f=sh['sin']; w=[ (1-u)*q+u*QT+f(u)*d for u in U]
    lo,hi=np.asarray(WB.DA.LITE6_SAFE.lower),np.asarray(WB.DA.LITE6_SAFE.upper); W=np.array(w); lim=float(np.minimum(W-lo,hi-W).min())
    zc,zg=low(q,d,f); T=1.875*np.abs(QT-q).max()/0.8+.5; t=np.linspace(0,1,201); mj=10*t**3-15*t**4+6*t**5
    P=np.array([(1-u)*q+u*QT+f(u)*d for u in mj]); v=np.abs(np.gradient(P,t[1]*T,axis=0)).max(); T_=np.array([K.fk(np.r_[0,0,0,x],'link_tcp')[:3,3] for x in P]); dt=t[1]*T; j=np.diff(T_,3,axis=0)/dt**3
    return cyl(q,d,f),zg.min(),sc(q,d,f),lim,v,float(np.sqrt((j**2).sum(1).mean()))
if __name__=='__main__':
    D={'原':[0]*6,'A 肩肘':[0,-.42,.15,0,0,0],'B 肩腕':[0,-.36,0,0,-.32,0],'C 肩肘小':[0,-.31,.36,0,-.06,0]}
    with Pool(2) as p:
        for n,d in D.items():
            R=np.array(p.map(g,[(q,d) for q in Q],chunksize=8)); print('%-8s 圓柱底最低 %.3f（中位 %.3f）｜夾爪最低 %.3f｜淨空 %.3f｜離關節極限 %.2f｜關節最快 %.2f rad/s｜夾爪急動 rms 中位 %.2f'%(n,R[:,0].min(),np.median(R[:,0]),R[:,1].min(),R[:,2].min(),R[:,3].min(),R[:,4].max(),np.median(R[:,5])))
