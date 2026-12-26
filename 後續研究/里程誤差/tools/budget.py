# 里程誤差預算：每次抓取，從最後一次用到的相機估計到合爪，車子走了多遠、轉多少；加上輪子里程與陀螺儀誤差後，抓取點相對車子會偏多少
# 誤差模型：車身前後、左右各自一個固定比例誤差 N(0, s)（輪徑、打滑），陀螺儀轉角比例誤差 N(0, g)，另加每公尺 s 的隨機走動；每趟抽 400 組
import json, re, sys, numpy as np
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'; rng=np.random.default_rng(0)
def ev(txt,what,extra=''):
    return [(float(m.group(1)),m.group(0)) for m in re.finditer(r'\{"t": ([\d.]+)[^\n]*?"what": "%s"[^\n]*'%what,txt) if extra in m.group(0)]
def seg(r,t0,t1,hand,s,g,n=150):
    T=r[:,0]; i,j=np.searchsorted(T,[t0,t1]); k=np.arange(i,j,5); k=np.r_[k,j]; p=r[k,1:4]; th=np.unwrap(p[:,2]); d=np.diff(p[:,:2],axis=0); dth=np.diff(th)
    c,s_=np.cos(th[:-1]),np.sin(th[:-1]); vb=np.c_[c*d[:,0]+s_*d[:,1],-s_*d[:,0]+c*d[:,1]]; L=np.abs(vb).sum(); path=np.hypot(*d.T)
    sx,sy=rng.normal(0,s,(2,n)); gg=rng.normal(0,g,n); E=[]
    for a in range(n):
        w=rng.normal(0,1,(len(vb),2))*(s*np.sqrt(np.maximum(path,1e-9)))[:,None]     # 隨機走動：每走 1 m 標準差 s 公尺
        v=vb*[1+sx[a],1+sy[a]]+w; t=th[0]+np.r_[0,np.cumsum(dth*(1+gg[a]))]; ce,se=np.cos(t[:-1]),np.sin(t[:-1])
        pe=p[0,:2]+np.array([(ce*v[:,0]-se*v[:,1]).sum(),(se*v[:,0]+ce*v[:,1]).sum()]); te=t[-1]
        # 物體在世界（＝最後一次看到時的里程座標）固定於 hand；控制器以為的車位置是 pe,te ⇒ 物體相對車的位置錯多少（換回真的車身座標）
        ct,st=np.cos(th[-1]),np.sin(th[-1]); ce1,se1=np.cos(te),np.sin(te); o=np.array(hand)
        rt=o-p[-1,:2]; re=o-pe; a_=np.array([ct*rt[0]+st*rt[1],-st*rt[0]+ct*rt[1]]); b_=np.array([ce1*re[0]+se1*re[1],-se1*re[0]+ce1*re[1]]); E.append(np.hypot(*(a_-b_)))
    return path.sum(), np.degrees(np.abs(dth).sum()), np.array(E)*1000
runs=[int(x) for x in sys.argv[1:]]; O={}
for R in runs:
    try: sup=open(B%R+'sup.log',errors='ignore').read(); w=open(B%R+'world.log',errors='ignore').read(); r=np.load(B%R+'d2_d2w.npz',allow_pickle=True)['rows'].astype(float)
    except Exception as x: print(R,'缺',str(x)[:60]); continue
    phc=[(t,s) for t,s in ev(w,'pick_phase') if '"phase": "CLOSE"' in s]; first=lambda L,t0=0: next((x for x in L if x[0]>t0),None)
    base=lambda t: r[np.searchsorted(r[:,0],t),1:3]
    def add(nm,a,b,hand):
        if a and b and 0<b-a<200: O.setdefault(nm,[]).append((b-a,)+seg(r,a,b,hand,0.01,0.005)+(R,))
    bc=first(ev(w,'bind_committed')); ap=first(ev(sup,'approach_started')); 
    if bc and ap: add('門把（開門）',ap[0],bc[0],base(bc[0])+[0.0,0.55])
    pe=first(ev(sup,'pick_estimate')); c1=first(phc,pe[0]) if pe else None
    if pe and c1:
        m=re.search(r'"T_grasp": \[([-\d.]+), ([-\d.]+)',w); add('圓柱',pe[0],c1[0],[float(m.group(1)),float(m.group(2))])
    dv=first(ev(w,'pick_dr_pose_vision')) or first(ev(sup,'dr_handle_vision')); c2=first(phc,dv[0]) if dv else None
    if dv and c2: m=re.search(r'"pose": \[([-\d.]+), ([-\d.]+)',dv[1]); add('抽屜把手',dv[0],c2[0],[float(m.group(1)),float(m.group(2))] if m else base(c2[0])+[0.7,0])
    mk=first(ev(sup,'dr_marker_early_used')) or first(ev(sup,'dr_marker_goal')); c3=first(phc,mk[0]) if mk else None
    if mk and c3: add('筆',mk[0],c3[0],base(c3[0])+[0.45,0])
    b2=first(ev(w,'door_bind2_committed')); lv=ev(sup,'door_leaf_vision')
    if bc and b2: add('回程門把：門軸位置（去程記的）',bc[0],b2[0],base(b2[0])+[0.3,0.4])
    if lv and b2: add('回程門把：門的角度（回程看的）',lv[-1][0],b2[0],base(b2[0])+[0.3,0.4])
print('%-22s %3s %7s %7s %7s | 里程誤差 1%%、轉角 0.5%% 時抓取點偏多少 mm：一般（中位） 較差（95%%）｜ 2%%、1%% 時約 2 倍'%('抓取','趟','隔秒','走公尺','轉度'))
for k,v in O.items():
    E=np.concatenate([x[3] for x in v]); print('%-22s %3d %7.1f %7.2f %7.0f | %6.1f %6.1f'%(k,len(v),np.median([x[0] for x in v]),np.median([x[1] for x in v]),np.median([x[2] for x in v]),np.median(E),np.percentile(E,95)))
