"""快速模擬一趟裡「車和手同時動」的秒數（依階段）與車停著的秒數；用來確認停車操作組真的停穩才動手臂。用法（repo 根目錄）：both_moving.py <趟名> …"""
import json,re,sys,numpy as np
D='evaluation/results/motm_direct/d2/'
for t in sys.argv[1:]:
    z=np.load(D+t+'_stub.npz')['rows']; T=z[:,0]; q=z[:,1:10]
    n=10; dt=T[n]-T[0]; v=np.hypot(*(q[n:,:2]-q[:-n,:2]).T)/dt; w=np.abs(np.unwrap(q[:,2])[n:]-np.unwrap(q[:,2])[:-n])/dt; a=np.abs(q[n:,3:]-q[:-n,3:]).max(1)/dt; tt=T[n:]
    P=[]
    for l in open(D+t+'.world.log',errors='ignore'):
        if not l.startswith('[d2w] {'): continue
        try: e=json.loads(l[6:])
        except Exception: continue
        if e.get('what','').endswith('_phase') or e.get('what') in('app_start','bind_committed','pass_start','pick_start'): P.append((e['t'],e.get('phase') or e['what'],e.get('task') or e['what'].split('_')[0]))
    P=[(0,'NAV','')]+P
    both=(v>0.03)&(a>0.05); m=json.load(open(D+t+'.json')); dtm=np.median(np.diff(tt))
    tot=both.sum()*dtm; by={}
    ts=[p[0] for p in P]; idx=np.searchsorted(ts,tt,side='right')-1
    for i in np.where(both)[0]: k=P[idx[i]][1]; by[k]=by.get(k,0)+dtm
    print(t,'車和手同時動 %.1f s'%tot,{k:round(x,1) for k,x in sorted(by.items(),key=lambda x:-x[1])[:9]},'車停著 %.1f s'%(((v<0.01)&(w<0.02)).sum()*dtm))
