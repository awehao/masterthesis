# 用 Isaac 實錄掃描重放「行人估計」：碰到人之前，什麼時候認出他在走、速度估得準不準；當時純看運動學還來不來得及離開他的走道
import sys,json,math,numpy as np
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import scan_peds as SP
VX,VY=0.26,0.25
def one(r,T=12.0):
    d=M+'evaluation/runs/m8house_d2_unified_%s/'%r; z=np.load(d+'log.npz'); L=z['L']; t=L[:,0]; Sc=np.load(d+'scans.npz')['S']
    G=np.array(json.load(open(d+'result.json'))['walkers']['log'],float); P=G[:,1:].reshape(len(G),-1,2); tg=G[:,0]
    B=np.stack([np.interp(tg,t,L[:,1]),np.interp(tg,t,L[:,2])],1); D=np.hypot(P[:,:,0]-B[:,None,0],P[:,:,1]-B[:,None,1])
    k,n=[(a[0],b[0]) for a,b in [np.where(D<=0.5505)]][0]; tc=tg[k]; v=np.gradient(P[:,n],tg,axis=0)
    sp=SP.ScanPeds(); amin,ainc=-3.14159,2*3.14159/359; rows=[]
    sc=json.load(open(d+'result.json')).get('scan_cfg') or {}
    for s in Sc[(Sc[:,0]>tc-T-6)&(Sc[:,0]<=tc)]:
        rg=s[4:].copy(); a=np.degrees(amin+ainc*np.arange(360))%360
        for c in SP.BLIND_C: rg[np.abs((a-c+180)%360-180)<=SP.BLIND_H]=np.inf
        sp.scan(s[0],s[1:4],rg,amin,ainc); sp.step(s[0],s[1:3]); i=np.argmin(abs(tg-s[0])); p,u=P[i,n],v[i]
        g=min(sp.G,key=lambda g:np.hypot(*(g.x[:2]-p)),default=None); ok=g is not None and np.hypot(*(g.x[:2]-p))<0.6
        q=s[1:3]; w=u/max(np.hypot(*u),1e-6); rel=q-p; al=rel@w; lat=rel@np.array([-w[1],w[0]]); 
        # 離開走道：沿他走道的垂直方向走；車在世界方向上的最大速度（菱形輪速限制近似 |vx|/VX+|vy|/VY<=1.4）
        th=s[3]; best=0
        for sg in (1,-1):
            e=sg*np.array([-w[1],w[0]]); c=np.array([math.cos(th)*e[0]+math.sin(th)*e[1],-math.sin(th)*e[0]+math.cos(th)*e[1]]); vm=min(VX/max(abs(c[0]),1e-6),VY/max(abs(c[1]),1e-6),0.36); need=max(0.60-sg*lat,0.0); tl=need/vm; tcross=max((al-math.sqrt(max(0.55**2-min(abs(lat),.55)**2,0)))/max(np.hypot(*u),1e-6),0); best=max(best,tcross-tl)
        rows.append((s[0]-tc,ok,np.hypot(*(g.x[2:]-u)) if ok else np.nan,np.hypot(*rel),al,lat,best,len(sp.G),np.hypot(*u)))
    return tc,n,np.array(rows,float)
for r in sys.argv[1:]:
    tc,n,R=one(r); W=R[R[:,0]>=-8]
    good=(R[:,1]>0)&(R[:,2]<0.12); i=len(R)-1
    while i>0 and R[i-1,1]>0: i-=1
    j=len(R)-1
    while j>0 and good[j-1]: j-=1
    e=R[-1]
    print('%s t=%.1f｜一直認得他是從碰前 %.1f s 起（距 %.2f m）｜速度一直準（<0.12）從 %.1f s 起｜碰前 5 秒：認得 %d%% 速度誤差中位 %.2f'%(r,tc,-R[i,0],R[i,3],-R[j,0],100*np.nanmean(R[R[:,0]>=-5,1]),np.nanmedian(R[R[:,0]>=-5,2])))
    print('   運動學餘裕（還剩幾秒可以開始離開走道；<0＝來不及）：',' '.join('%.0fs:%+.1f'%(-x,R[np.argmin(abs(R[:,0]+x)),6]) for x in (8,7,6,5,4,3,2,1)),'｜離走道中線',' '.join('%+.2f'%R[np.argmin(abs(R[:,0]+x)),5] for x in (6,4,2,0)))
