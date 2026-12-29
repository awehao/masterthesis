"""拉抽屜時控制端以為的手左右偏多少（離線重播：新版 40 趟沒加誤差的真實軌跡與光達，輪子加假設誤差）。
用法：離線核對.py <每趟抽幾組> [只算前幾趟]；三種：只靠輪子（現在）、滑軌定位（LASER_LINE=1）、照樣用光達補（LASER_HOLD=0）"""
import json, sys, math, os, numpy as np
from multiprocessing import Pool
H=os.path.dirname(os.path.abspath(__file__)); M='/home/howardchen/masterthesis/'; sys.path[:0]=[H+'/待裝',M+'evaluation',M+'evaluation/b_weight',M+'src/ammr_wholebody_mpc']
import odo_err, odo_laser as OL, door_pass_ctrl as P
K=P.K; NS=int(sys.argv[1]); F=[r for r in map(json.loads,open(M+'後續研究/E_整機協調比較/新情況40種_1228/isaac.jsonl')) if r['group']=='NM' and r['verdict'].startswith('OK')]
if len(sys.argv)>2: F=F[:int(sys.argv[2])]
def times(d):
    T={}
    def walk(o):
        if isinstance(o,dict):
            w=o.get('what')
            if w in ('attach_drawer','unbind_drawer','unbind') and 't' in o: T.setdefault(w,o['t'])
            else: [walk(v) for v in o.values() if isinstance(v,(dict,list))]
        elif isinstance(o,list) and o and isinstance(o[0],dict): [walk(v) for v in o]
    walk({k:v for k,v in json.load(open(d+'result.json')).items() if k!='walkers'}); return T
def one(r):
    d=M+'evaluation/runs/m8house_d2_unified_%d/'%r['run']; A=np.load(d+'log.npz')['L']; S=np.load(d+'scans.npz')['S']; T=times(d); ta,tu,tb=T['attach_drawer'],T['unbind_drawer'],T['unbind']
    Z=A[(A[:,0]>=tb)&(A[:,0]<=tu+0.05)]; S=S[(S[:,0]>=tb)&(S[:,0]<=tu)]; ia,iu=np.searchsorted(Z[:,0],[ta,tu]); iu=min(iu,len(Z)-1)
    h=lambda q,a: K.fk(np.r_[q,a[4:10]],'link_tcp')[:2,3]; u=h(Z[iu][1:4],Z[iu])-h(Z[ia][1:4],Z[ia]); u/=np.hypot(*u); n=np.array([-u[1],u[0]]); out=[]
    for s in range(NS):
        sd=9000+r['run']*10+s; V={}
        for nm,line,hold in (('輪子',False,True),('滑軌',True,True),('光達',False,False)):
            OL.LaserOdo.LINE,OL.LaserOdo.HOLD=line,hold; o=OL.LaserOdo(odo_err.OdoErr(.01,.01,.005,60,sd,'start'),-math.pi,2*math.pi/359,sd,skip=((0.,0.,1.05),)); k=0; e=[]
            for i,z in enumerate(Z):
                hl=ia<=i<=iu; o.hold=hl; ha=K.fk(np.r_[0.,0.,0.,z[4:10]],'link_tcp')[:2,3] if hl else None
                q=o.step(z[1:4],.01,t=z[0],hand=ha,line=u if hl else None)
                while k<len(S) and S[k,0]<=z[0]+1e-6: o.scan(S[k,4:],z[0]); k+=1
                if hl and (i-ia)%10==0 or i==iu: e.append(h(q,z)-h(z[1:4],z))
            e=(np.array(e)-e[0])*1e3; V[nm]=[float(e[-1]@n),float(e[-1]@u),float(np.abs(e@n).max())]
        out.append(V)
    return r['run'],r.get('lay'),out
if __name__=='__main__':
    with Pool(2) as p: R=p.map(one,F,chunksize=1)
    json.dump(R,open(H+'/離線核對.json','w'),ensure_ascii=False)
    for nm in ('輪子','滑軌','光達'):
        X=np.array([v[nm] for _,_,o in R for v in o]); print('%s n=%d｜左右偏 標準差 %.1f mm，最大 %.1f，超過 5 mm %.0f%%｜途中左右最大 中位 %.1f｜前後偏 標準差 %.1f，超過 5 mm %.0f%%｜合起來超過 5 mm %.0f%%'%(nm,len(X),X[:,0].std(),abs(X[:,0]).max(),100*(abs(X[:,0])>5).mean(),np.median(X[:,2]),X[:,1].std(),100*(abs(X[:,1])>5).mean(),100*(np.hypot(X[:,0],X[:,1])>5).mean()))
