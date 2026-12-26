# 光達修正里程的「晃動」：1 秒內、3 秒內相對位移的誤差（手抓著門把時最怕這個），和抓取點偏多少一起看，比較不同弱約束參數
# 用法：jitter.py "S_XY0=0.004 S_TH0=0.001|S_XY0=0.0006 …" <趟號…>
import sys, math, numpy as np
import rel_err as RE
from scan_odo import ScanOdo, _w
from odo_err import OdoErr
T=RE.T; D={k:getattr(ScanOdo,k) for k in ('S_XY','S_XY0','S_TH','S_TH0','KF_N','S_R','GATE1')}
def rel(L,Q,k):
    c,s=np.cos(L[:-k,2]),np.sin(L[:-k,2]); a=np.c_[c*(L[k:]-L[:-k])[:,0]+s*(L[k:]-L[:-k])[:,1],-s*(L[k:]-L[:-k])[:,0]+c*(L[k:]-L[:-k])[:,1]]
    c,s=np.cos(Q[:-k,2]),np.sin(Q[:-k,2]); b=np.c_[c*(Q[k:]-Q[:-k])[:,0]+s*(Q[k:]-Q[:-k])[:,1],-s*(Q[k:]-Q[:-k])[:,0]+c*(Q[k:]-Q[:-k])[:,1]]
    return np.hypot(*(a-b).T)*1000
for v in sys.argv[1].split('|'):
    for k,x in D.items(): setattr(ScanOdo,k,x)
    for kv in v.split(): k,x=kv.split('='); setattr(ScanOdo,k,type(D[k])(float(x)))
    E1,E3,M,G=[],[],[],[]
    for R in map(int,sys.argv[2:]):
        S=np.load(RE.B%R+'scans.npz')['S']; Tm,Q,r0=S[:,0],S[:,1:4],S[:,4:]; r=r0+np.random.default_rng(0).normal(0,0.015,r0.shape); o=OdoErr(0.01,0.01,0.005,0,0,'start'); so=ScanOdo(-math.pi,2*math.pi/359,skip=RE.SKIP)
        L=np.array([so.step(o.step(Q[i],0.1,t=Tm[i]),r[i]) for i in range(len(Tm))]); E1.append(rel(L,Q,10)); E3.append(rel(L,Q,30)); M.append(np.hypot(*(L-Q)[:,:2].T)*1000)
        for nm,a,b,h in RE.windows(R):
            i,j=[min(int(np.searchsorted(Tm,x)),len(Tm)-1) for x in (a,b)]; p=np.r_[h,1.0]; tr=np.linalg.inv(T(Q[j]))@p
            G.append(float(np.hypot(*(np.linalg.inv(T(L[j]))@T(L[i])@np.linalg.inv(T(Q[i]))@p-tr)[:2])*1000))
    a,b,m,g=map(lambda x:np.concatenate([np.atleast_1d(y) for y in x]),(E1,E3,M,G))
    print('%-44s 1 秒 %.1f／%.1f　3 秒 %.1f／%.1f　整趟 %.1f／%.1f　抓取 %.1f／最大 %.1f mm'%(v or '原本',np.median(a),np.percentile(a,95),np.median(b),np.percentile(b,95),np.median(m),m.max(),np.median(g),g.max()),flush=True)
