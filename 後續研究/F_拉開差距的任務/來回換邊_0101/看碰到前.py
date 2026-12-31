import json,numpy as np,sys
# 每趟：離行人最近的時刻前 3 秒到後 0.4 秒，車與最近行人的相對位置（車身座標）、兩者速度、行人是否剛轉頭
for r in sys.argv[1:]:
    d='evaluation/runs/m8house_d2_unified_%s/'%r
    z=np.load(d+'log.npz'); L=z['L']; c=[str(x) for x in z['cols']]; t=L[:,0]
    W=json.load(open(d+'result.json'))['walkers']; G=np.array(W['log'],float); P=G[:,1:].reshape(len(G),-1,2); tg=G[:,0]
    B=np.stack([np.interp(tg,t,L[:,1]),np.interp(tg,t,L[:,2])],1); D=np.hypot(P[:,:,0]-B[:,None,0],P[:,:,1]-B[:,None,1])
    k0,n=np.unravel_index(D.argmin(),D.shape); T0=tg[k0]; dt=np.median(np.diff(tg))
    print('== %s 最近 %.3f m 在 t=%.1f，行人 %s；≤0.55 共 %.1f 秒'%(r,D.min(),T0,W['names'][n],(D.min(1)<=0.55).sum()*dt))
    ev=json.load(open(d+'sup.json')); E=ev if isinstance(ev,list) else ev.get('events',[])
    s=[(e.get('t'),e.get('what') or e.get('ev')) for e in E if isinstance(e,dict) and e.get('t') is not None and e['t']<=T0][-3:]; print('   前面的事件',s)
    v=np.gradient(P[:,n],tg,axis=0); sg=np.sign(v[:,0]+v[:,1]*1e-3)
    for T in np.arange(T0-3.6,T0+.5,.4):
        k=np.argmin(abs(tg-T)); i=min(np.searchsorted(t,T),len(t)-1); j=max(i-30,0); th=L[i,3]; R=np.array([[np.cos(th),np.sin(th)],[-np.sin(th),np.cos(th)]])
        q=R@(P[k,n]-L[i,1:3]); vb=R@((L[i,1:3]-L[j,1:3])/max(t[i]-t[j],1e-6)); vw=R@v[k]; o=[(W['names'][m],round(float(D[k,m]),2)) for m in range(P.shape[1]) if m!=n and D[k,m]<1.3]
        print('  %.1f 車(%.2f,%.2f,%3.0f°) 距 %.2f 人在前%+.2f左%+.2f｜車速 前%+.2f左%+.2f 命令 %+.2f%+.2f｜人速 前%+.2f左%+.2f 其他近的 %s'%(tg[k]-T0,L[i,1],L[i,2],np.degrees(th),D[k,n],*q,*vb,L[i,16],L[i,17],*vw,o))
