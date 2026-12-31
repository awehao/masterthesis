# 每次「介入」（從開始到交回）：對同一位行人換邊幾次、這段最近距離多少；換邊時上一次的邊有沒有拿到「不換邊」的優惠
import json,glob,numpy as np,collections
runs=[]
for D in ('任務甲_考試','任務甲_第二次比較'):
    for k in ('new','stop','holistic','rl'):
        for l in open(f'後續研究/F_拉開差距的任務/{D}/{k}/isaac.jsonl'):
            r=json.loads(l); runs.append((k,r['run']))
off=8.01; EP=[]; nf=nk=0
for k,r in runs:
    d='evaluation/runs/m8house_d2_unified_%s/'%r
    try: j=json.load(open(d+'d2_d2w.json')); L=np.load(d+'log.npz')['L']; G=np.array(json.load(open(d+'result.json'))['walkers']['log'],float)
    except Exception as e: continue
    P=G[:,1:].reshape(len(G),-1,2); tg=G[:,0]; B=np.stack([np.interp(tg,L[:,0],L[:,1]),np.interp(tg,L[:,0],L[:,2])],1); D=np.hypot(P[:,:,0]-B[:,None,0],P[:,:,1]-B[:,None,1]).min(1)
    E=[e for e in j['events'] if str(e.get('what','')).startswith('yield_topo') and e.get('t_ys') is not None]; cur=None
    for e in E+[dict(what='yield_topo_release',t_ys=1e9)]:
        if 'release' in e['what'] or (cur and e['t_ys']-cur['t'][-1]>15):
            if cur:
                t0=cur['t'][0]+off; t1=min(e['t_ys'],cur['t'][-1]+4)+off; m=(tg>=t0)&(tg<=t1)
                if m.any(): EP.append((k,r,cur['f'],float(D[m].min()),t1-t0,cur['n']))
            cur=None
            if 'release' in e['what']: continue
        if cur is None: cur=dict(t=[],s={},f=0,n=0)
        cur['t'].append(e['t_ys']); cur['n']+=1; cl=e.get('cls') or 'N'
        for c in ([] if cl=='N' else cl.split(',')):
            i,sg=c[:-1],c[-1]
            if i in cur['s'] and cur['s'][i]!=sg:
                cur['f']+=1; nf+=1
            cur['s'][i]=sg
print('趟數',len(runs),'介入次數',len(EP),'換邊總次數',nf)
for lo,hi in ((0,0),(1,1),(2,2),(3,99)):
    A=np.array([e[3] for e in EP if lo<=e[2]<=hi]); 
    if len(A): print('換邊 %d–%d 次：%d 次介入，最近中心距中位 %.2f m，碰到人（≤0.55）%d（%.1f%%），擦邊 ≤0.65 %d（%.1f%%）'%(lo,hi,len(A),np.median(A),(A<=.5505).sum(),100*(A<=.5505).mean(),(A<=.65).sum(),100*(A<=.65).mean()))
