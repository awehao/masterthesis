"""回到走過的地方時，光達修正有沒有接回去程（離線重播：沒加誤差的 40 趟真實軌跡與光達，輪子加假設誤差、每道光達加 1.5 cm 雜訊）。
看的量：回程抓門把那一刻的誤差 − 去程抓門把那一刻的誤差（控制器記的門把位置是去程看的，所以只有「差了多少」會讓手抓歪）。
用法：離線.py <每趟抽幾組> <趟數，0＝全部> <做法…>；做法名稱見 V。"""
import sys, os, json, math, numpy as np
from multiprocessing import Pool
H=os.path.dirname(os.path.abspath(__file__)); M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation']
import odo_err, scan_odo as SO
class Old(SO.ScanOdo):
    """優先用最早的關鍵影格；OLD_D 以內已有任何關鍵影格就不再加新的。"""
    N,R,YAW=4,1.0,9.0
    def refs(self):
        Q=np.array([k[0] for k in self.kf]); d=np.hypot(Q[:,0]-self.q[0],Q[:,1]-self.q[1]); c=[i for i in range(len(d)) if d[i]<self.R]   # 編號小＝早
        o=tuple(c[:self.N]) if len(c)>=2 else tuple(sorted(int(i) for i in np.argsort(d)[:self.KF_N] if d[i]<self.KF_R)) or (len(d)-1,)
        if o!=self.sel:
            self.sel=o; self.RP=np.vstack([self.kf[i][1] for i in o]); self.RN=np.vstack([self.kf[i][2] for i in o]); self.tree=SO.cKDTree(self.RP)
        return float(d.min())
    def add_kf(self,P,ok):
        if self.kf and min(np.hypot(*(k[0][:2]-self.q[:2])) for k in self.kf)<self.KF_D: return
        super().add_kf(P,ok)
class Old8(Old): N,R=8,1.6
class Old4w(Old): N,R=4,1.6
V=dict(現在=SO.ScanOdo,先用舊的=Old,先用舊的8張=Old8,先用舊的遠=Old4w)
def times(d):
    T={}
    def walk(o):
        if isinstance(o,dict):
            if 'what' in o and 't' in o: T.setdefault(o['what'],[]).append(o['t'])
            else: [walk(v) for v in o.values() if isinstance(v,(dict,list))]
        elif isinstance(o,list) and o and isinstance(o[0],dict): [walk(v) for v in o]
    walk({k:v for k,v in json.load(open(d+'result.json')).items() if k!='walkers'}); return T
def one(a):
    run,sd,nm=a; d=M+'evaluation/runs/m8house_d2_unified_%d/'%run; A=np.load(d+'log.npz')['L']; S=np.load(d+'scans.npz')['S']; T=times(d)
    base=odo_err.OdoErr(.01,.01,.005,60,sd,'start'); rng=np.random.default_rng(7000+sd); so=V[nm](-math.pi,2*math.pi/359,skip=((0.,0.,1.05),)); E=[]; j=0; tl=S[0,0]
    ix=np.clip(np.searchsorted(A[:,0],S[:,0]),0,len(A)-1)
    for s,i in zip(S,ix):
        q=A[i,1:4]; qw=base.step(q,max(s[0]-tl,1e-3)); tl=s[0]; r=np.where(np.isfinite(s[4:]),s[4:],np.inf); e=so.step(qw,r+rng.normal(0,.015,len(r)))-q; E.append([s[0],e[0],e[1],(e[2]+math.pi)%(2*math.pi)-math.pi])
    E=np.array(E); at=lambda t:np.median(E[(E[:,0]>=t-.5)&(E[:,0]<=t+.5)],0)[1:]
    return run,sd,nm,{k:[round(float(x),5) for x in at(t)] for k,t in ev(T).items()},len(so.kf)
def ev(T):
    b,u=sorted(T['bind']),sorted(T['unbind']); o={'去程抓門把':b[0]}
    if len(b)>1: o['回程抓門把']=b[-1]
    if len(u)>1: o['回程放門把']=u[-1]
    if T.get('attach_drawer'): o['抓抽屜']=T['attach_drawer'][0]
    return o
if __name__=='__main__':
    NS,N=int(sys.argv[1]),int(sys.argv[2]); nm=sys.argv[3:]; F=[r['run'] for r in map(json.loads,open(M+'後續研究/E_整機協調比較/新情況40種_1228/isaac.jsonl')) if r['group']=='NM' and r['verdict'].startswith('OK')]; F=F[:N] if N else F
    if nm==['看事件']:
        print({k:v[:6] for k,v in times(M+'evaluation/runs/m8house_d2_unified_%d/'%F[0]).items()}); sys.exit()
    with Pool(2) as p: R=p.map(one,[(r,9000+10*r+s,n) for r in F for s in range(NS) for n in nm],chunksize=1)
    json.dump(R,open(H+'/離線_%s.json'%'_'.join(nm),'w'),ensure_ascii=False)
    for n in nm:
        X=[r for r in R if r[2]==n]
        for k in ('抓抽屜','回程抓門把','回程放門把'):
            D=np.array([np.array(r[3][k])-np.array(r[3]['去程抓門把']) for r in X if k in r[3]])*[1e3,1e3,180/math.pi]
            if len(D): print('%s｜%s n=%d｜x 標準差 %.1f mm 最大 %.1f｜y %.1f mm 最大 %.1f｜轉角 %.2f 度｜平面 >5 mm %.0f%%'%(n,k,len(D),D[:,0].std(),abs(D[:,0]).max(),D[:,1].std(),abs(D[:,1]).max(),D[:,2].std(),100*(np.hypot(D[:,0],D[:,1])>5).mean()))
        print('   關鍵影格 中位 %d 張'%np.median([r[4] for r in X]))
