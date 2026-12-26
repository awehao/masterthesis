# 手抓著門把（回程關門、去程開門）或抽屜把手期間：控制端估計的底盤位置跟真的差多少，從抓住那一刻起算（mm／度）；手的位置＝底盤＋手臂，所以這個差就是手被要求偏離把手的量
import json, sys, math, numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
def T(p): c,s=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.0]])
for a in sys.argv[1:]:
    j=json.load(open(D+a+'_stub.json')); L=np.array(j['odo']['log']); st=np.load(D+a+'_stub.npz')['rows']; w=open(D+a+'.world.log',errors='ignore').read().splitlines()
    ev=[]
    for l in w:
        if l.startswith('[d2w] {'):
            try: ev.append(json.loads(l[6:]))
            except ValueError: pass
    seg=[]
    for i,e in enumerate(ev):
        if e.get('what')=='door_bind2_ack': t0=e['t']; t1=next((x['t'] for x in ev[i:] if x.get('phase') in ('RELEASE','OPEN','RETREAT') or x.get('what') in ('door_release2_ack','world_end','engineering_abort')),L[-1,0]); seg.append(('回程關門',t0,t1))
    for n,t0,t1 in seg:
        M=L[(L[:,0]>=t0)&(L[:,0]<=t1)]; R=[T(r[4:7])@np.linalg.inv(T(r[1:4])) for r in M]; q=st[np.searchsorted(st[:,0],t0)]
        out=[]
        for r,E in zip(M,R):
            p=np.array([r[1],r[2],1.0]); d=(E@np.linalg.inv(R[0])@np.r_[(R[0]@p)[:2],1.0])-(R[0]@p); dy=math.degrees(math.atan2((E@np.linalg.inv(R[0]))[1,0],(E@np.linalg.inv(R[0]))[0,0])); out.append((r[0]-t0,1000*math.hypot(*d[:2]),dy))
        k=np.linspace(0,len(out)-1,min(9,len(out))).astype(int); print(a,n,'%.1f–%.1f s'%(t0,t1),'最大 %.1f mm %.2f 度；'%(max(o[1] for o in out),max(abs(o[2]) for o in out)),' '.join('%.1fs:%.1f/%.2f'%out[i] for i in k))
