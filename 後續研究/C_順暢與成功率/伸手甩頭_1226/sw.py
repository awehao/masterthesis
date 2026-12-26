# sw.py <dir>… : heading against its reference, wrong-way swing, arm jerk (reach part and to the bin), time to closing, hand error at closing, from offline trajectories
import json,sys,os,glob,numpy as np
B='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'; wr=lambda x:(x+np.pi)%(2*np.pi)-np.pi; K=np.ones(5)/5; tot={}
def jk(t,q,a,b):
    g=np.arange(a,b,0.05); Q=np.stack([np.convolve(np.interp(g,t,q[:,j]),K,'valid') for j in range(q.shape[1])],1); J=np.diff(Q,3,axis=0)/0.05**3; return float(np.sqrt((J**2).sum(1).mean()))
for d_ in sys.argv[1:]:
    rows=[]
    for f in sorted(glob.glob(d_+'/cyl_*_base.npy')):
        r=int(f.split('_')[-2]); Z=np.load(f); ev=json.load(open(B%r+'d2_d2w.json'))['events']; a=[e for e in ev if e['what']=='pick_start'][0]; bg=a['base_goal']
        try: res=json.loads(open('%s/%d.txt'%(d_,r)).read().strip().splitlines()[-1])
        except Exception: res={}
        T=res.get('T') or Z[-1,0]; fl=[e for e in ev if e['what']=='pick_app' and e['t']<=a['t']][-1]['app']['flow']; m=Z[:,0]<T; q=Z[m,4:7]; lk=q[0,2]; d=np.hypot(q[:,0]-bg[0],q[:,1]-bg[1]); w=np.maximum.accumulate(np.clip((fl['r_turn']-d)/(fl['r_turn']-fl['r_in']),0,1))
        e=wr(q[:,2]-(lk+w*wr(bg[2]-lk))); y=np.unwrap(q[:,2]); s=np.sign(y[-1]-y[0]) or 1; z=s*y; i=int(np.abs(e).argmax())
        o=dict(run=r,dev=np.degrees(np.abs(e).max()),at=d[i],back=np.degrees((np.maximum.accumulate(z)-z).max()),ja=jk(Z[:,0],Z[:,7:13],0,T),ja_all=jk(Z[:,0],Z[:,7:13],0,Z[-1,0]),jb=jk(Z[:,0],Z[:,4:6],0,T),T=T,end=res.get('end'),qpk=res.get('qpk'),b0=res.get('b0_close'),dr=res.get('drift')); rows.append(o)
        print('%-14s %d 離導引 %3.0f°（站位外 %.2f）轉錯 %3.0f° 手臂急動 %5.2f 全 %5.2f 底盤急動 %4.2f 合爪 %.2f s 收 %s 關節峰速 %s 合爪離站位 %s 合爪中手移 %s'%(os.path.basename(d_),r,o['dev'],o['at'],o['back'],o['ja'],o['ja_all'],o['jb'],T,o['end'],o['qpk'],o['b0'],o['dr']))
    if rows: print('%-14s ＝ n %d 離導引 %.0f° 轉錯 %.0f° 手臂急動 %.2f 全 %.2f 底盤 %.2f 合爪 %.2f s 沒成 %d'%(os.path.basename(d_),len(rows),np.mean([x['dev'] for x in rows]),np.mean([x['back'] for x in rows]),np.mean([x['ja'] for x in rows]),np.mean([x['ja_all'] for x in rows]),np.mean([x['jb'] for x in rows]),np.mean([x['T'] for x in rows]),sum(x['end']!='ok' for x in rows)))
