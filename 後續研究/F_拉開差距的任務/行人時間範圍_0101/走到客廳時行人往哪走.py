import json,numpy as np
rows=json.load(open('後續研究/F_拉開差距的任務/行人時間範圍_0101/分段統計.json'))
# 回程往門走、車第一次從北往南越過 y=3.2 的時刻；此時 l1 的位置與走向；之後 15 秒最近距離
def go(line,nm):
    for m in ('new','holistic','rl','stop'):
        out=[]
        for r in rows:
            if r['m']!=m or r['mins'][3] is None and r['mins'][2] is None: continue
            D='evaluation/runs/m8house_d2_unified_%s/'%r['run']; R=json.load(open(D+'result.json')); G=np.array(R['walkers']['log'],float); tg=G[:,0]; P=G[:,1:].reshape(len(G),-1,2); n=[k for k,a in enumerate(R['walkers']['names']) if a.endswith(nm)][0]
            L=np.load(D+'log.npz')['L']; x=np.interp(tg,L[:,0],L[:,1]); y=np.interp(tg,L[:,0],L[:,2])
            if y.max()<7: continue
            i0=y.argmax(); w=np.where(y[i0:]<line)[0]
            if not len(w): continue
            i=i0+w[0]; v=(P[min(i+5,len(tg)-1),n]-P[max(i-5,0),n]); d=np.hypot(P[:,n,0]-x,P[:,n,1]-y); j=np.searchsorted(tg,tg[i]+15)
            out.append((tg[i],P[i,n,0],np.sign(v[0]) if abs(v[0])>abs(v[1]) else 0,d[max(i-50,0):j].min(),r['seed']))
        o=np.array(out); print(nm,m,'n=%d 時刻 %.0f～%.0f 中位 %.0f'%(len(o),*np.percentile(o[:,0],[5,95]),np.median(o[:,0])),'行人 x 四分位',np.round(np.percentile(o[:,1],[0,25,50,75,100]),1),'往左走 %d 往右 %d'%((o[:,2]<0).sum(),(o[:,2]>0).sum()),'15 s 內 ≤0.6: %d ≤1.0: %d ≤1.5: %d'%((o[:,3]<=.6).sum(),(o[:,3]<=1).sum(),(o[:,3]<=1.5).sum()))
go(3.2,'l1')
