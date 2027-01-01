import json,numpy as np
rows=json.load(open('後續研究/F_拉開差距的任務/行人時間範圍_0101/分段統計.json'))
def ev(r):
    e=json.load(open('evaluation/runs/m8house_d2_unified_%s/sup.json'%r)); return e if isinstance(e,list) else e.get('events',[])
for m in ('new','holistic','rl','stop'):
    for r in rows:
        if r['m']!=m or r['mins'][2] is None or r['mins'][2]>(0.65 if m!='stop' else .70): continue
        D='evaluation/runs/m8house_d2_unified_%s/'%r['run']; R=json.load(open(D+'result.json')); G=np.array(R['walkers']['log'],float); tg=G[:,0]; P=G[:,1:].reshape(len(G),-1,2)
        L=np.load(D+'log.npz')['L']; x=np.interp(tg,L[:,0],L[:,1]); y=np.interp(tg,L[:,0],L[:,2]); q=np.hypot(P[:,:,0]-x[:,None],P[:,:,1]-y[:,None]); dm=q.min(1)
        E=ev(r['run']); T={}
        for v in E:
            if isinstance(v,dict) and v.get('t') is not None: T.setdefault(v.get('what'),v['t'])
        a=T.get('chain_to_drawer',0); b=T.get('return_costmap_preclear',1e9); w=(tg>=a)&(tg<b); i=np.where(w)[0][dm[w].argmin()]; t=tg[i]
        prev=[v for v in E if isinstance(v,dict) and v.get('t') is not None and v['t']<=t and v.get('what') not in ('dr_goal_reconverted',)][-1]
        nx=[v for v in E if isinstance(v,dict) and v.get('t') is not None and v['t']>t and v.get('what') not in ('dr_goal_reconverted',)][:1]
        print(m,r['ex'][4:],r['seed'],r['run'],'%.2f'%dm[i],'t=%.0f 離開茶几後 %.0f s 車(%.1f,%.1f) %s'%(t,t-a,x[i],y[i],R['walkers']['names'][q[i].argmin()][7:]),'前',prev['what'],round(t-prev['t'],1),'後',(nx[0]['what'],round(nx[0]['t']-t,1)) if nx else None)
