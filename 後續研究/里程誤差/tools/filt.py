# 邊走邊更新要用哪種濾波：拿 Isaac 真的相機量測序列（含雜訊、更新率、延遲）＋里程誤差模型，算合爪時抓取點還差多少
import json, re, sys, math, numpy as np
sys.path.insert(0,'/home/howardchen/masterthesis/後續研究/里程誤差/邊走邊更新'); from odo_err import OdoErr
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'; NJ=6; LAT=0.10; V=0.04
def T(p): c,s=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.0]])
def load(R):
    d=json.load(open(B%R+'frames_meta.json')); sup=open(B%R+'sup.log',errors='ignore').read(); w=open(B%R+'world.log',errors='ignore').read()
    F=d if isinstance(d,list) else d.get('frames',d); m=re.search(r'\{"t": ([\d.]+), "what": "pick_estimate"',sup); te=float(m.group(1)); i=w.index('"what": "pick_start"')
    tc=float(re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:]).group(1))
    g=np.array(json.loads(re.search(r'"T_grasp": (\[[^\]]*\])',w).group(1).replace(']',']')) if False else [float(x) for x in re.search(r'"T_grasp": \[([-\d.]+), ([-\d.]+)',w).groups()])
    ob=[]
    for f in F:
        if f.get('t_obs') is None or not f.get('cyl') or f['cyl'].get('p') is None or not te-1.6<=f['t_obs']<=tc: continue
        p=np.array(f['cyl']['p'][:3],float); C=np.array(f['cam_T_fk'],float) if f.get('cam_T_fk') is not None else None
        z=float((p-C[:3,3])@C[:3,2]) if C is not None else 9.0
        ob.append((float(f['t_obs']),f.get('src') or 'wrist',p,abs(z)))
    r=np.load(B%R+'d2_d2w.npz',allow_pickle=True)['rows'].astype(float)[:, :4]; k=(r[:,0]>te-4)&(r[:,0]<tc+0.02)
    b=[x[2][:2] for x in ob if x[1]=='base']; pt=np.median(np.array(b),0) if b else np.median(np.array([x[2][:2] for x in ob]),0)
    return R,te,tc,ob,r[k],pt
class Med:
    def __init__(s,win,n): s.w,s.n,s.q=win,n,[]
    def add(s,t,p):
        s.q=[x for x in s.q if t-x[0]<=s.w]+[(t,p)]; return np.median(np.array([x[1] for x in s.q]),0) if len(s.q)>=s.n else None
class Ema:
    def __init__(s,a): s.a,s.x=a,None
    def add(s,t,p): s.x=p if s.x is None else s.x+s.a*(p-s.x); return s.x
class Lin:      # 最近 win 秒做直線擬合，外插到最新量測時刻
    def __init__(s,win,n,ext=0.0): s.w,s.n,s.e,s.q=win,n,ext,[]
    def add(s,t,p):
        s.q=[x for x in s.q if t-x[0]<=s.w]+[(t,p)]
        if len(s.q)<s.n: return None
        a=np.array([x[0]-t for x in s.q]); y=np.array([x[1] for x in s.q]); A=np.c_[np.ones(len(a)),a]; c=np.linalg.lstsq(A,y,rcond=None)[0]; return c[0]+c[1]*s.e
class AB:       # 位置＋漂移速度的 alpha-beta 濾波
    def __init__(s,a,b): s.a,s.b,s.x,s.v,s.t=a,b,None,np.zeros(2),None
    def add(s,t,p):
        if s.x is None: s.x,s.t=p,t; return p
        dt=max(t-s.t,1e-3); x=s.x+s.v*dt; e=p-x; s.x=x+s.a*e; s.v=np.clip(s.v+s.b*e/dt,-0.02,0.02); s.t=t; return s.x
E={'看一次':None,'中位 1.0 s 3 筆（現在）':lambda:Med(1.0,3),'中位 0.9 s 2 筆':lambda:Med(0.9,2),'中位 0.5 s 2 筆':lambda:Med(0.5,2),'最新一筆':lambda:Ema(1.0),'平滑 0.7':lambda:Ema(0.7),'平滑 0.5':lambda:Ema(0.5),'直線 1.3 s 3 筆':lambda:Lin(1.3,3),'直線＋外插 0.2 s':lambda:Lin(1.3,3,0.2),'位置速度 0.6/0.15':lambda:AB(0.6,0.15)}
runs=[]
for R in map(int,sys.argv[3:]):
    try: runs.append(load(R))
    except Exception as x: print(R,'缺',str(x)[:80])
S=[float(x) for x in sys.argv[1].split(',')]; ZC=float(sys.argv[2]); out={k:[] for k in E}; last=[]
for R,te,tc,ob,r,pt in runs:
    for j in range(NJ):
        o=OdoErr(S[0],S[1],S[2],60.0,1000*j+R,'start'); q=r[:,1:4]; Q=np.array([o.step(q[i],float(r[i,0]-r[i-1,0]) if i else 0.01,True) for i in range(len(r))]); at=lambda t: min(np.searchsorted(r[:,0],t),len(r)-1)
        rel=lambda t: T(Q[at(t)])@np.linalg.inv(T(q[at(t)]))
        seq=[(t,s,(rel(t)@np.r_[p[:2],1.0])[:2],z) for t,s,p,z in ob]; pre=[x for x in seq if x[0]<=te]
        e0=np.median(np.array([x[2] for x in pre[-4:]]),0) if pre else seq[0][2]
        post=[x for x in seq if x[0]>te and not (x[1]!='base' and x[3]<ZC)]; tr=(rel(tc)@np.r_[pt,1.0])[:2]; c,s=math.cos(q[-1][2]),math.sin(q[-1][2])
        if j==0: last.append(tc-post[-1][0] if post else 99)
        for k,mk in E.items():
            d=np.zeros(2)
            if mk is not None:
                f=mk(); g=np.zeros(2); tl=te; tg=te; ev=[]
                for t,sr,p,z in post:
                    if np.hypot(*(p-e0-g))>0.04+0.005*(t-tg): continue
                    tg=t; y=f.add(t,p)
                    if y is not None: g=y-e0; ev.append((t+LAT,g.copy()))
                ev.append((tc,None)); g=np.zeros(2); t0=te
                for t,gn in ev:
                    t=min(t,tc); e=g-d; n=np.hypot(*e); d=d+e*min(1.0,V*(t-t0)/n) if n>1e-9 else d; t0=t
                    if gn is not None and t<tc: g=gn
            x=e0+d-tr; out[k].append((np.hypot(*x)*1000,))
print('誤差模型 %s、手腕相機近距界線 %.2f m；%d 趟 × %d 組；最後一筆能用的量測離合爪 中位 %.2f s、95%% %.2f s'%(sys.argv[1],ZC,len(runs),NJ,np.median(last),np.percentile(last,95)))
for k,v in out.items(): v=np.array(v)[:,0]; print('  %-22s 中位 %5.1f  90%% %5.1f  95%% %5.1f  最差 %5.1f mm；>5 mm %4.1f%%  >8 mm %4.1f%%'%(k,np.median(v),np.percentile(v,90),np.percentile(v,95),v.max(),100*np.mean(v>5),100*np.mean(v>8)))
