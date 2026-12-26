# 光達修正的平滑時間 TAU 要多長：同一批錄下的路線與光達，只換 TAU，算「最後看到目標 → 合爪」抓取點偏多少。用法：tau_sweep.py calc <暫存夾> <抽樣> <趟號…>（算好每張掃描的結果存檔）；tau_sweep.py show <暫存夾>
import glob, json, math, os, sys, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[HERE, HERE+'/../邊走邊更新']
from rel_err import windows, T, B, SKIP, ScanOdo, OdoErr
def q_(M): return np.array([M[0,2],M[1,2],math.atan2(M[1,0],M[0,0])])
def smooth(W,L,tau):
    C=None; O=np.empty_like(W); k=1-(1-min(0.01/tau,1.0))**10
    for i in range(len(W)):
        w=T(W[i]); Ct=T(L[i])@np.linalg.inv(w)
        if C is None: C=Ct
        now=C@w; now=now@T(q_(np.linalg.inv(now)@(Ct@w))*k); C=now@np.linalg.inv(w); O[i]=q_(now)
    return O
if sys.argv[1]=='calc':
    D,sd=sys.argv[2],int(sys.argv[3]); os.makedirs(D,exist_ok=True)
    for R in map(int,sys.argv[4:]):
        f='%s/%d_%d.npz'%(D,R,sd)
        if os.path.exists(f): continue
        try: S=np.load(B%R+'scans.npz')['S']; win=windows(R)
        except Exception as e: print(R,'缺',repr(e)[:80]); continue
        Tm,Q,r0=S[:,0],S[:,1:4],S[:,4:]; r=r0+np.random.default_rng(sd).normal(0,0.015,r0.shape); o=OdoErr(0.01,0.01,0.005,0,sd,'start'); so=ScanOdo(-math.pi,2*math.pi/359,skip=SKIP); W,L=[],[]
        for i in range(len(Tm)): qo=o.step(Q[i],0.1,t=Tm[i]); W.append(qo); L.append(so.step(qo,r[i]))
        np.savez(f,Tm=Tm,Q=Q,W=W,L=L,win=json.dumps(win,ensure_ascii=False))
else:
    G={}
    for f in sorted(glob.glob(sys.argv[2]+'/*.npz')):
        z=np.load(f); Tm,Q,W,L=z['Tm'],z['Q'],z['W'],z['L']; win=json.loads(str(z['win']))
        for tau in (0.01,0.2,0.4,0.6,0.8,1.2,2.0,3.0):
            X=smooth(W,L,tau); dv=np.diff(X-W,axis=0)[:,:2]/0.1; G.setdefault('v',{}).setdefault(tau,[]).append(1000*np.sqrt((dv**2).mean()))
            for nm,a,b,h in win:
                i,j=[min(int(np.searchsorted(Tm,x)),len(Tm)-1) for x in (a,b)]; p=np.r_[h,1.0]; tr=np.linalg.inv(T(Q[j]))@p
                G.setdefault(nm,{}).setdefault(tau,[]).append(float(np.hypot(*(np.linalg.inv(T(X[j]))@T(X[i])@np.linalg.inv(T(Q[i]))@p-tr)[:2])*1000))
    for nm,g in G.items(): print(nm,len(next(iter(g.values()))),' '.join('TAU%.2g: %.1f/%.1f/%.1f'%(t,np.median(v),np.percentile(v,95),max(v)) for t,v in g.items()))
