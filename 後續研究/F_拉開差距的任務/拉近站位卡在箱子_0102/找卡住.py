# 伸手接近段：車離站位 >0.5 m，卻在半徑 0.25 m 內待 >=8 s ⇒ 卡住（只看客廳 y<6；抽屜櫃前停下來開抽屜是正常的）
import json,glob,sys,numpy as np
from collections import defaultdict
rows=[]
for f in sorted(glob.glob('後續研究/F_拉開差距的任務/**/isaac.jsonl',recursive=True)):
    for l in open(f):
        try: r=json.loads(l)
        except Exception: continue
        rows.append((f.split('/')[2]+'/'+'/'.join(f.split('/')[3:-1]),r))
cnt=defaultdict(lambda:[0,0]); seen=set()
for src,r in rows:
    if r['run'] in seen: continue
    seen.add(r['run'])
    p=f"evaluation/runs/m8house_d2_unified_{r['run']}/"
    try: d=json.load(open(p+'d2_d2w.json')); L=np.load(p+'log.npz',allow_pickle=True)['L']
    except Exception: continue
    ev=d.get('events') or []
    a=[e for e in ev if e.get('what')=='pick_start']
    if not a: continue
    b=np.array(a[0]['base_goal'][:2]); t0=a[0]['t']; t=L[:,0]
    i0=np.searchsorted(t,t0); i1=min(np.searchsorted(t,t0+60),len(t)); P=L[i0:i1:10,1:3]; T=t[i0:i1:10]
    best=(0,None)
    i=0
    for i in range(0,len(P),5):
        k=i
        while k<len(P) and np.hypot(*(P[k]-P[i]))<0.25: k+=1
        if P[i][1]<6.0 and np.hypot(*(P[i]-b))>0.5 and T[k-1]-T[i]>best[0]: best=(T[k-1]-T[i],P[i].round(2).tolist(),round(float(T[i]),1))
    cnt[r['group']][0]+=1
    if best[0]>=8:
        cnt[r['group']][1]+=1
        print(src,r['group'],r['seed'],r['run'],r['verdict'],'停',round(float(best[0]),1),'秒 在',best[1],'站位',b.round(2).tolist(),'dmin',r.get('walk_dmin'),'pull0.6?',sum(1 for e in d['ctrl_events'] if e.get('what')=='flow_pull' and e['shift_m']>=0.5))
print({k:v for k,v in cnt.items()})
