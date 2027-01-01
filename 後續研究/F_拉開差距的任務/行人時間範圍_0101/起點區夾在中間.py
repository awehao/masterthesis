import json,numpy as np
rows=json.load(open('後續研究/F_拉開差距的任務/行人時間範圍_0101/分段統計.json')); T={}
for r in rows:
    if r['mins'][0] is None or r['mins'][0]>.5505: continue
    D='evaluation/runs/m8house_d2_unified_%s/'%r['run']; R=json.load(open(D+'result.json')); G=np.array(R['walkers']['log'],float); tg=G[:,0]; P=G[:,1:].reshape(len(G),-1,2); nm=R['walkers']['names']
    L=np.load(D+'log.npz')['L']; x=np.interp(tg,L[:,0],L[:,1]); y=np.interp(tg,L[:,0],L[:,2]); q=np.hypot(P[:,:,0]-x[:,None],P[:,:,1]-y[:,None]); e=np.argmax(y>0.3) if (y>.3).any() else len(y)
    i=int(np.argmax((q[:e].min(1)<=.5505))); n=q[i].argmin(); o=np.sort(q[i])[1]
    # 首次進入兩人走道之間（−3.4<y<−2.8）到碰到
    between=-3.5<y[i]<-2.7 and o<0.9
    print(r['ex'][4:],r['m'],r['seed'],r['run'],'t=%.1f 車(%.2f,%.2f) 碰 %s 另一位 %.2f %s'%(tg[i],x[i],y[i],nm[n][7:],o,'夾在兩人中間' if between else ''))
    T.setdefault(r['m'],[0,0]); T[r['m']][0]+=1; T[r['m']][1]+=between
print(T)
