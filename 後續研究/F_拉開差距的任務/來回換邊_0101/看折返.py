import json,numpy as np,sys
# 碰到人的趟：第一次 ≤0.55 的時刻、那位行人上次轉頭是多久以前、轉頭時離車多遠、之後車與人同方向走了多久
for r in sys.argv[1:]:
    d='evaluation/runs/m8house_d2_unified_%s/'%r
    z=np.load(d+'log.npz'); L=z['L']; t=L[:,0]
    W=json.load(open(d+'result.json'))['walkers']; G=np.array(W['log'],float); P=G[:,1:].reshape(len(G),-1,2); tg=G[:,0]
    B=np.stack([np.interp(tg,t,L[:,1]),np.interp(tg,t,L[:,2])],1); D=np.hypot(P[:,:,0]-B[:,None,0],P[:,:,1]-B[:,None,1])
    k,n=[(a[0],b[0]) for a,b in [np.where(D<=0.5505)]][0]; v=np.gradient(P[:,n],tg,axis=0); vb=np.gradient(B,tg,axis=0)
    s=(v@v[k-3])>0; q=np.where(~s[:k])[0]; kt=q[-1] if len(q) else 0
    m=slice(max(k-int(3/np.median(np.diff(tg))),0),k); u=v[m]/np.maximum(np.linalg.norm(v[m],axis=1,keepdims=True),1e-6); same=float(np.mean((u*vb[m]).sum(1)))
    print('%s 第一次碰 t=%.1f %s 車(%.2f,%.2f)；行人上次轉頭在 %.1f 秒前，那時相距 %.2f m；碰前 3 秒車沿行人方向的平均速度 %+.2f，行人 %.2f；碰人總時間 %.1f s'%(r,tg[k],W['names'][n],*B[k],tg[k]-tg[kt],D[kt,n],same,np.linalg.norm(v[k-3]),(D.min(1)<=.5505).sum()*np.median(np.diff(tg))))
