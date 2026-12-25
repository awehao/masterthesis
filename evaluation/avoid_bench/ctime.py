"""計算時間（單一程序、閒置核心）：同一趟裡把同一拍的輸入餵給每一種做法，量每次呼叫的時間。ctime.py 路線:種子 ..."""
import sys, time, os; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import lockstep as L, numpy as np, copy, json
KIND=['old','vo','mppi@BACK=0.5','dp@BACK=0.2','topo@BACK=0.2']; MS={k:[] for k in KIND}; GM=[]; SH=[]
_lim=L.ScanSafetyShield._cmd_cb
def cb(self,m):
    w=time.perf_counter(); r=_lim(self,m); SH.append(1e3*(time.perf_counter()-w)); return r
L.ScanSafetyShield._cmd_cb=cb
_ap=L.Tap.apply; cur=[None]
def ap(self,t,q,v,X,obs,dt):
    if not isinstance(self.L,L.YS.YieldSide):
        P=self.node.latest_path; rec.append((t,np.array(q,float),np.array(v,float),[np.array(x) for x in X],copy.deepcopy(obs),dt,None if P is None else np.array([[p.pose.position.x,p.pose.position.y] for p in P.poses])))
    return _ap(self,t,q,v,X,obs,dt)
L.Tap.apply=ap
for a in sys.argv[1:]:
    nm,sd=a.split(':'); rec=[]
    o,H,S,tap=L.run('n1',nm,int(sd),'dp@BACK=0.2',trace=True); GM.append(o['solve_ms'])
    for k in KIND:
        Y=L.make_layer(k,S['grid'],True); isold=isinstance(Y,L.YS.YieldSide); Y.ref_dt=0.05
        for t,q,v,X,obs,dt,P in rec:
            X2=[x.copy() for x in X]; w=time.perf_counter()
            Y.apply(t,q,v,X2,obs,dt,**({} if isold else dict(path=P))); MS[k].append(1e3*(time.perf_counter()-w))
print('拍數',len(MS['old']))
for k in KIND: x=np.array(MS[k]); print(k.ljust(16),'平均 %.2f 中位 %.2f p95 %.2f p99 %.2f 最大 %.2f ms；超過 10 ms 的拍 %.2f%%'%(x.mean(),np.median(x),np.percentile(x,95),np.percentile(x,99),x.max(),100*(x>10).mean()))
print('GMPC 求解平均 ms',np.round(GM,2),'Shield 每拍 平均 %.2f p99 %.2f ms'%(np.mean(SH),np.percentile(SH,99)))
json.dump({k:np.round(v,3).tolist() for k,v in MS.items()},open('/home/howardchen/.cache/avoid_bench/final/ctime.json','w'))
