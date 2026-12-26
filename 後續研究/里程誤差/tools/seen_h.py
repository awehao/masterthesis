# 門把（開門）與抽屜把手：開始伸手到合爪之間，相機最後一次有效量到是合爪前幾秒、車還要走多遠、最長空窗、量測散布
import json, re, sys, math, numpy as np
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'; O={'門把':[], '抽屜把手':[]}
for R in map(int,sys.argv[1:]):
    try: d=json.load(open(B%R+'frames_meta.json')); sup=open(B%R+'sup.log',errors='ignore').read(); w=open(B%R+'world.log',errors='ignore').read(); r=np.load(B%R+'d2_d2w.npz',allow_pickle=True)['rows'].astype(float)
    except Exception as e: print(R,str(e)[:50]); continue
    F=d if isinstance(d,list) else d.get('frames',d); s=np.r_[0,np.cumsum(np.hypot(*np.diff(r[:,1:3],axis=0).T))]; at=lambda t: s[min(np.searchsorted(r[:,0],t),len(s)-1)]
    ev=lambda txt,what: [float(m.group(1)) for m in re.finditer(r'\{"t": ([\d.]+)[^\n]*?"what": "%s"'%what,txt)]
    ap=ev(sup,'approach_started'); bc=ev(w,'bind_committed')
    def add(nm,t0,t1,obs):
        ob=[x for x in obs if t0-0.6<=x[0]<=t1]; v=[x for x in ob if x[1] is not None]
        if len(v)<2: O[nm].append((R,t1-t0,at(t1)-at(t0),np.nan,np.nan,np.nan,np.nan,len(v),np.nan)); return
        P=np.array([x[1] for x in v]); T=[t0]+[x[0] for x in v if x[0]>t0]+[t1]; g=np.diff(T); k=int(np.argmax(g)); med=np.median(P,0); e=1000*np.hypot(*(P-med)[:,:2].T)
        O[nm].append((R,t1-t0,at(t1)-at(t0),t1-v[-1][0],at(t1)-at(v[-1][0]),g[k],at(T[k+1])-at(T[k]),len(v),np.percentile(e,90)))
    if ap and bc:
        ob=[]
        for f in F:
            if f.get('src')=='base' or f.get('t_obs') is None: continue
            T_=f.get('T_base_handle'); p=None
            if T_ is not None:
                q=f['q']; c,s_=math.cos(q[2]),math.sin(q[2]); T_=np.array(T_).reshape(4,4); p=(c*T_[0,3]-s_*T_[1,3]+q[0], s_*T_[0,3]+c*T_[1,3]+q[1])
            ob.append((f['t_obs'],p))
        # 抓到門把的時刻＝閉爪；bind_committed 略晚
        add('門把',ap[0],bc[0],ob)
    dv=ev(sup,'dr_handle_vision'); i=w.find('"kind": "drawer"'); m=re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:]) if i>=0 else None
    if dv and m: add('抽屜把手',dv[0],float(m.group(1)),[(f['t_obs'],tuple(f['hdl']['origin'][:2]) if f['hdl'].get('origin') is not None else None) for f in F if 'hdl' in f and f.get('t_obs') is not None])
for k,v in O.items():
    A=np.array(v,float)
    if not len(A): print(k,'無'); continue
    q=lambda j: '%.2f（最差 %.2f）'%(np.nanmedian(A[:,j]),np.nanmax(A[:,j])); print(k,'趟數',len(A),'一筆都沒有的趟',int((A[:,7]<2).sum()),'｜伸手',q(1),'秒 車走',q(2),'m｜最後一次量到離合爪',q(3),'秒 車還要走',q(4),'m｜最長空窗',q(5),'秒 車走',q(6),'m｜散布（90%）',q(8),'mm｜筆數中位 %.0f'%np.nanmedian(A[:,7]))
