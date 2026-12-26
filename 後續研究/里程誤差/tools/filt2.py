# 同 filt.py，只比「最新一筆」配不同的擋門（擋掉認錯的量測）；另加人工認錯：每筆 5% 機率偏 1–4 cm
import sys, math, numpy as np
sys.argv=[sys.argv[0]]+sys.argv[1:]; A=sys.argv[:]; import importlib.util
src=open('/home/howardchen/masterthesis/後續研究/里程誤差/tools/filt.py',encoding='utf-8').read(); i=src.index("runs=[]\nfor R"); exec(src[:i])
runs=[]
for R in map(int,A[4:]):
    try: runs.append(load(R))
    except Exception as x: print(R,'缺',str(x)[:80])
S=[float(x) for x in A[1].split(',')]; ZC=float(A[2]); PB=float(A[3])
G={'現在：中位 1.0 s 3 筆、4 cm':('med',1.0,3,None),'中位 0.5 s 2 筆、4 cm':('med',0.5,2,None),'最新、4 cm':('ema',1.0,0,None),'最新、先 4 後 1.2 cm':('ema',1.0,0,0.012),'平滑 0.7、先 4 後 1.2 cm':('ema',0.7,0,0.012),'最新、先 4 後 1.8 cm':('ema',1.0,0,0.018),'中位 0.9 s 3 筆、先 4 後 1.2':('med',0.9,3,0.012)}
out={k:[] for k in G}; rj={k:0 for k in G}
for R,te,tc,ob,r,pt in runs:
    for j in range(NJ):
        rg=np.random.default_rng(7*R+j); o=OdoErr(S[0],S[1],S[2],60.0,1000*j+R,'start'); q=r[:,1:4]; Q=np.array([o.step(q[i],float(r[i,0]-r[i-1,0]) if i else 0.01,True) for i in range(len(r))]); at=lambda t: min(np.searchsorted(r[:,0],t),len(r)-1)
        rel=lambda t: T(Q[at(t)])@np.linalg.inv(T(q[at(t)]))
        def bad(p):
            if rg.random()<PB: a=rg.uniform(0,2*math.pi); return p+rg.uniform(0.01,0.04)*np.array([math.cos(a),math.sin(a)])
            return p
        seq=[(t,s,bad((rel(t)@np.r_[p[:2],1.0])[:2]),z) for t,s,p,z in ob]; pre=[x for x in seq if x[0]<=te]
        e0=np.median(np.array([x[2] for x in pre[-4:]]),0) if pre else seq[0][2]
        post=[x for x in seq if x[0]>te and not (x[1]!='base' and x[3]<ZC)]; tr=(rel(tc)@np.r_[pt,1.0])[:2]
        for k,(ty,a,n,tight) in G.items():
            f=Med(a,n) if ty=='med' else Ema(a); d=np.zeros(2); g=np.zeros(2); tg=te; ok=0; rr=0; ev=[]
            for t,sr,p,z in post:
                lim=(0.04 if tight is None or ok<3 or rr>=3 else tight)+0.01*(t-tg)*(1 if tight else 0.5)
                if np.hypot(*(p-e0-g))>lim: rj[k]+=1; rr+=1; continue
                ok+=1; rr=0; tg=t; y=f.add(t,p)
                if y is not None: g=y-e0; ev.append((t+LAT,g.copy()))
            ev.append((tc,None)); g=np.zeros(2); t0=te
            for t,gn in ev:
                t=min(t,tc); e=g-d; m=np.hypot(*e); d=d+e*min(1.0,V*(t-t0)/m) if m>1e-9 else d; t0=t
                if gn is not None and t<tc: g=gn
            out[k].append(np.hypot(*(e0+d-tr))*1000)
print('誤差模型 %s、近距界線 %.2f m、認錯機率 %.0f%%；%d 趟 × %d 組'%(A[1],ZC,PB*100,len(runs),NJ))
for k,v in out.items(): v=np.array(v); print('  %-28s 中位 %5.1f  90%% %5.1f  95%% %5.1f  最差 %5.1f mm；>8 mm %4.1f%%；擋掉 %d 筆'%(k,np.median(v),np.percentile(v,90),np.percentile(v,95),v.max(),100*np.mean(v>8),rj[k]))
