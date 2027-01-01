import json,glob,numpy as np
B=[((0.95,3.0),0.2),((0.95,5.4),0.2)]
def dline(p,b):
    n=max(int(np.hypot(*(b-p))/0.04),1)+1; Q=p+np.linspace(0,1,n)[:,None]*(b-p); out=[]
    for c,h in B:
        v=np.maximum(np.abs(Q-np.array(c))-h,0); d=np.hypot(v[:,0],v[:,1]); out.append((d.min(),d[-1]))
    return out
def clear(p,b,thr): return all(d>=min(thr,e-0.02) for d,e in dline(p,b))
seen=set(); res={t:[] for t in(0.30,0.36,0.42,0.48)}; N=0; rows=[]
for f in sorted(glob.glob('後續研究/F_拉開差距的任務/**/isaac.jsonl',recursive=True)):
    if 'normal' in f: continue
    for l in open(f):
        r=json.loads(l)
        if r['run'] in seen or r['group']=='NS' or 1321<=r['seed']<=1326: continue
        seen.add(r['run']); p=f"evaluation/runs/m8house_d2_unified_{r['run']}/"
        try: d=json.load(open(p+'d2_d2w.json')); L=np.load(p+'log.npz',allow_pickle=True)['L']
        except Exception: continue
        ev=d['events']; a=[e for e in ev if e.get('what')=='pick_start']
        if not a: continue
        b=np.array(a[0]['base_goal'][:2]); t=L[:,0]; tg=[e['t'] for e in ev if e.get('what') in('pick_gripped','pick_attach','cyl_attach','pick_lifted') ]
        cl=[e['t'] for e in ev if e.get('what')=='pick_reach_clear']; t0=cl[0] if cl else a[0]['t']
        i0=np.searchsorted(t,t0); N+=1; row=[r['group'],r['seed'],r['run']]
        for thr in res:
            dl=None
            for i in range(i0,min(i0+6000,len(t)),10):
                if clear(L[i,1:3],b,thr): dl=t[i]-t0; break
            res[thr].append(99 if dl is None else dl); row.append(None if dl is None else round(float(dl),1))
        rows.append(row)
print('趟數',N)
for thr,v in res.items():
    v=np.array(v); print(thr,'一開始就不通',int((v>0.2).sum()),'晚 >1 s',int((v>1).sum()),'晚 >4 s',int((v>4).sum()),'中位(受影響)',np.median(v[v>0.2]) if (v>0.2).any() else None)
for r in rows:
    if r[5] is None or r[5]>3: print(r)
