# 雷射修正里程：每次抓取「最後一次看到目標 → 合爪」這段，抓取點相對車子偏多少（只靠輪子 vs 雷射修正），用真的那一趟的路線與雷射。
# 用法：rel_err.py <抽樣編號,…> <輸出 jsonl> <趟號…>；每趟每編號一行。誤差設定同 budget.py（輪子 1%、陀螺儀 0.5%、每走 1 m 隨機 1 cm），雷射每道 15 mm 雜訊。
import json, os, re, sys, time, math, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[HERE, HERE+'/../邊走邊更新']
from scan_odo import ScanOdo, _w; from odo_err import OdoErr
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'
def ev(txt,what,extra=''): return [(float(m.group(1)),m.group(0)) for m in re.finditer(r'\{"t": ([\d.]+)[^\n]*?"what": "%s"[^\n]*'%what,txt) if extra in m.group(0)]
SKIP=[tuple(float(y) for y in x.split(',')) for x in os.environ.get('SKIP','0,0,1.05').split(';') if x]   # 門軸在 (0,0)、門扇長 0.95
def T(p): c,s=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.0]])
def windows(R):
    """[(抓取, 最後看到, 合爪, 目標 xy)]，抓法同 tools/budget.py"""
    sup=open(B%R+'sup.log',errors='ignore').read(); w=open(B%R+'world.log',errors='ignore').read(); r=np.load(B%R+'d2_d2w.npz',allow_pickle=True)['rows'].astype(float)
    first=lambda L,t0=0: next((x for x in L if x[0]>t0),None); base=lambda t: r[min(np.searchsorted(r[:,0],t),len(r)-1),1:3]; O=[]
    phc=[x for x in ev(w,'pick_phase') if '"phase": "CLOSE"' in x[1]]; add=lambda nm,a,b,h: O.append((nm,a[0],b[0],[float(x) for x in h])) if a and b and 0<b[0]-a[0]<230 else None
    bc=first(ev(w,'bind_committed')); ap=first(ev(sup,'approach_started')); add('門把',ap,bc,base(bc[0])+[0.0,0.55]) if bc else None
    pe=first(ev(sup,'pick_estimate')); c1=first(phc,pe[0]) if pe else None
    if pe and c1: m=re.search(r'"T_grasp": \[([-\d.]+), ([-\d.]+)',w); add('圓柱',pe,c1,[m.group(1),m.group(2)])
    dv=first(ev(w,'pick_dr_pose_vision')) or first(ev(sup,'dr_handle_vision')); c2=first(phc,dv[0]) if dv else None
    if dv and c2: m=re.search(r'"pose": \[([-\d.]+), ([-\d.]+)',dv[1]); add('抽屜把手',dv,c2,[m.group(1),m.group(2)] if m else base(c2[0])+[0.7,0])
    b2=first(ev(w,'door_bind2_committed')); lv=ev(sup,'door_leaf_vision')
    if bc and b2: add('門軸（去程記的）',bc,b2,base(b2[0])+[0.3,0.4])
    if lv and b2: add('門的角度（回程看的）',lv[-1],b2,base(b2[0])+[0.3,0.4])
    return O
if __name__=='__main__':
    for kv in os.environ.get('SO','').split(): k,v=kv.split('='); setattr(ScanOdo,k,type(getattr(ScanOdo,k))(float(v)))   # 試不同參數：SO="S_XY=0.02 KF_N=8"
    seeds=[int(x) for x in sys.argv[1].split(',')]; out=open(sys.argv[2],'a')
    for R in map(int,sys.argv[3:]):
        try: S=np.load(B%R+'scans.npz')['S']; win=windows(R)
        except Exception as e: print(R,'缺',repr(e)[:80]); continue
        Tm,Q,r0=S[:,0],S[:,1:4],S[:,4:]
        for sd in seeds:
            r=r0+np.random.default_rng(sd).normal(0,0.015,r0.shape); o=OdoErr(0.01,0.01,0.005,0,sd,'start'); so=ScanOdo(-math.pi,2*math.pi/359,skip=SKIP); W,L,N=[],[],[]; t0=time.perf_counter()
            for i in range(len(Tm)): qo=o.step(Q[i],0.1,t=Tm[i]); W.append(qo); L.append(so.step(qo,r[i])); N.append(so.stat.get('nin',0))
            ms=(time.perf_counter()-t0)/len(Tm)*1e3; W,L=np.array(W),np.array(L); g={}
            for nm,a,b,h in win:
                i,j=[min(int(np.searchsorted(Tm,x)),len(Tm)-1) for x in (a,b)]; p=np.r_[h,1.0]; tr=np.linalg.inv(T(Q[j]))@p
                e=lambda X: float(np.hypot(*(np.linalg.inv(T(X[j]))@T(X[i])@np.linalg.inv(T(Q[i]))@p-tr)[:2])*1000)
                g[nm]=[round(e(W),1),round(e(L),1),round(b-a,1)]
            ew,el=[np.hypot(*(X-Q)[:,:2].T)*1000 for X in (W,L)]; al=np.degrees(np.abs(_w(L[:,2]-Q[:,2])))
            # 每 10 秒雷射修正自己多了多少誤差（相對位移）：找是哪一段造成的
            seg=[]
            for i in range(0,len(Tm)-100,100): E=np.linalg.inv(np.linalg.inv(T(Q[i]))@T(Q[i+100]))@(np.linalg.inv(T(L[i]))@T(L[i+100])); seg.append([round(float(Tm[i]),0),round(float(np.hypot(E[0,2],E[1,2])*1000),1),round(math.degrees(math.atan2(E[1,0],E[0,0])),2)])
            out.write(json.dumps(dict(run=R,seed=sd,ms=round(ms,2),grasp=g,wheel=[round(float(ew.max()),1),round(float(ew[-1]),1)],laser=[round(float(el.max()),1),round(float(el[-1]),1)],yaw_max=round(float(al.max()),2),nin_min=int(min(N[1:])),seg=seg),ensure_ascii=False)+'\n'); out.flush()
