import json,os,numpy as np,collections,sys
F='後續研究/F_拉開差距的任務/'
rows=[]
for ex in ('任務甲_考試','任務甲_第二次比較'):
    for m in ('new','stop','holistic','rl'):
        p=F+ex+'/'+m+'/isaac.jsonl'
        if not os.path.exists(p): print('no',p); continue
        seen={}
        for l in open(p):
            d=json.loads(l)
            if 'no_data' in str(d.get('verdict')): continue
            seen[d['seed']]=d
        for s,d in seen.items():
            r=d['run']; D='evaluation/runs/m8house_d2_unified_%s/'%r
            if not os.path.exists(D+'result.json'): print('miss',r); continue
            R=json.load(open(D+'result.json')); G=np.array(R['walkers']['log'],float); tg=G[:,0]; P=G[:,1:].reshape(len(G),-1,2)
            z=np.load(D+'log.npz'); L=z['L']; L=L[:,[0,1,2,3]]
            x=np.interp(tg,L[:,0],L[:,1]); y=np.interp(tg,L[:,0],L[:,2]); q=np.hypot(P[:,:,0]-x[:,None],P[:,:,1]-y[:,None]); dm=q.min(1)
            # 階段：起點區去程（第一次 y>-0.6 之前）、去程客廳（到 pick 完成）、往抽屜、回程
            e=json.load(open(D+'sup.json')); E=e if isinstance(e,list) else e.get('events',[])
            T={}
            for v in E:
                if isinstance(v,dict) and v.get('t') is not None: T.setdefault(v.get('what') or v.get('ev'),v['t'])
            out=np.argmax(y>0.3) if (y>0.3).any() else len(y)
            t1=tg[out] if out<len(y) else 1e9
            t2=T.get('chain_to_drawer',1e9); t3=T.get('return_costmap_preclear',1e9)
            st=np.where(tg<t1,0,np.where(tg<t2,1,np.where(tg<t3,2,3)))
            la=R.get('latch') or {}
            mins=[float(dm[st==k].min()) if (st==k).any() else None for k in range(4)]
            dur=[float((st==k).sum()*np.median(np.diff(tg))) for k in range(4)]
            rows.append(dict(ex=ex,m=m,seed=s,run=r,mins=mins,dur=dur,latch=la.get('why'),who=la.get('who'),dl=float(dm[-1]),t=tg[-1],ok=str(d.get('verdict'))[:30]))
json.dump(rows,open('後續研究/F_拉開差距的任務/行人時間範圍_0101/分段統計.json','w'),ensure_ascii=False)
print('受力中止、行人在 1 m 內：')
for r in rows:
    if r['latch'] and r['dl']<1.0: print(r['ex'][4:],r['m'],r['seed'],r['run'],r['latch'],r['who'],'末距 %.3f 全程最近 %.3f'%(r['dl'],min(v for v in r['mins'] if v is not None)))
N=['起點區','客廳到茶几','往抽屜','回程']
for ex in ('任務甲_考試','任務甲_第二次比較'):
    for m in ('new','stop','holistic','rl'):
        A=[r for r in rows if r['m']==m and r['ex']==ex]
        print(ex[4:],m,len(A),[(N[k],sum(1 for r in A if r['mins'][k] is not None and r['mins'][k]<=0.5505),'%.2f'%np.median([r['mins'][k] for r in A if r['mins'][k] is not None]),'%.0fs'%np.median([r['dur'][k] for r in A if r['mins'][k] is not None])) for k in range(4)])
