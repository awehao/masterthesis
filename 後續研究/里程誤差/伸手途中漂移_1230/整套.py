"""（回程接回去程_1230/離線整套.py 的複本，多兩個環境變數 KF_R、OLD_N）整套重播：輪子誤差＋光達修正＋（門把校正、優先用舊掃描），量「控制器以為的門把」和「真的門把」差多少（沿門扇法線＝手伸得夠不夠深；5 趟回程抓空都是這個方向差 4.8 mm 以上）。
軌跡、光達、看到門把的影格都取自沒加誤差的 40 趟（新情況40種_1228）。用法：離線整套.py <每趟抽幾組> <趟數，0＝全部>"""
import sys, os, json, math, numpy as np
from multiprocessing import Pool
H0=os.path.dirname(os.path.abspath(__file__)); H=os.path.join(os.path.dirname(H0),'回程接回去程_1230'); M='/home/howardchen/masterthesis/'; sys.path[:0]=[H+'/待裝/新',H,M+'evaluation',M+'evaluation/b_weight',M+'src/ammr_wholebody_mpc']
import odo_err, odo_laser as OL, scan_odo as SO, 離線 as O, door_pass_ctrl as P
assert OL.__file__.startswith(H) and SO.__file__.startswith(H); K=P.K; SO.ScanOdo.KF_R=float(os.environ.get('KF_R','1.6')); SO.ScanOdo.OLD_N=int(os.environ.get('OLD_N','8'))
V={'現在':(0,0),'只用舊掃描':(1,0),'只在抓住時校正':(0,1),'兩個都用':(1,1)}
def one(a):
    run,sd=a; d=M+'evaluation/runs/m8house_d2_unified_%d/'%run; A=np.load(d+'log.npz')['L']; S=np.load(d+'scans.npz')['S']; T=O.times(d); b,u=sorted(T['bind']),sorted(T['unbind']); da,du=T['attach_drawer'][0],T['unbind_drawer'][0]
    out={}
    for nm,(old,anc) in V.items():
        SO.ScanOdo.OLD,OL.ANCHOR,OL.DOORPHI,OL.LaserOdo.LINE=bool(old),bool(anc),True,True; o=OL.LaserOdo(odo_err.OdoErr(.01,.01,.005,60,sd,'start'),-math.pi,2*math.pi/359,sd,skip=((0.,0.,1.05),)); k=0; E=[]
        for z in A:
            t=z[0]; hd=b[0]<=t<u[0] or b[-1]<=t<u[-1]; dr=da<=t<du; o.hold=hd or dr; ha=K.fk(np.r_[0.,0.,0.,z[4:10]],'link_tcp')[:2,3] if o.hold else None
            q=o.step(z[1:4],.01,t=t,hand=ha,line=np.array([math.cos(DR),math.sin(DR)]) if dr else None); E.append((t,*(q-z[1:4]),z[35]))
            while k<len(S) and S[k,0]<=t+1e-6: o.scan(S[k,4:],t); k+=1
        E=np.array(E); at=lambda t:np.median(E[(E[:,0]>=t-.15)&(E[:,0]<=t+.02)][:,1:3],0); e1=at(b[0]); r={}
        t=b[-1]; ph=math.radians(float(np.interp(t,E[:,0],E[:,4]))); c,s=math.cos(ph),math.sin(ph); Rm=np.array([[c,s],[-s,c]]); g=(np.zeros(2) if anc else Rm@e1)-at(t); r['回程抓門把']=[1e3*float(g@[s,c]),1e3*float(g@[c,-s])]
        r['算出來的偏差']=[1e3*float(x) for x in (o.e1 if o.e1 is not None else (0,0))]
        i=np.arange(0,len(E)-10,10); st=np.hypot(*(E[i+10,1:3]-E[i,1:3]).T); r['每 0.1 s 位置跳多少']=[1e3*float(st.max()),1e3*float(np.percentile(st,99))]; r['ms']=[float(np.percentile(o.ms,50)),float(np.percentile(o.ms,99))]; r['e1']=[float(1e3*x) for x in e1]
        out[nm]=r
    return run,sd,out
DR=0.0
if __name__=='__main__':
    NS,N=int(sys.argv[1]),int(sys.argv[2]); W=int(sys.argv[3]) if len(sys.argv)>3 else 2; V={k:V[k] for k in (sys.argv[4].split(',') if len(sys.argv)>4 else V)}; R0=[r['run'] for r in map(json.loads,open(M+'後續研究/E_整機協調比較/新情況40種_1228/isaac.jsonl')) if r['group']=='NM' and r['verdict'].startswith('OK')]; R0=R0[:N] if N else R0
    with Pool(W) as p: R=p.map(one,[(r,9500+10*r+s) for r in R0 for s in range(NS)],chunksize=1)
    json.dump(R,open(H0+'/整套_%s_%s.json'%(os.environ.get('KF_R','1.6'),os.environ.get('OLD_N','8')),'w'),ensure_ascii=False)
    for nm in V:
        print('【%s】n=%d'%(nm,len(R)))
        for w in ('回程抓門把',):
            X=np.array([r[2][nm][w] for r in R]); print('  %s｜沿法線 均值 %.1f 標準差 %.1f 最大 %.1f，超過 4.5 mm %d 趟、超過 6 mm %d 趟｜沿門扇 標準差 %.1f'%(w,X[:,0].mean(),X[:,0].std(),np.abs(X[:,0]).max(),(np.abs(X[:,0])>4.5).sum(),(np.abs(X[:,0])>6).sum(),X[:,1].std()))
        X=np.array([r[2][nm]['每 0.1 s 位置跳多少'] for r in R]); Y=np.array([r[2][nm]['ms'] for r in R]); print('  每 0.1 s 補多少 最大（中位趟） %.1f mm、99%% %.1f mm；每張掃描算 %.1f／%.1f ms'%(np.median(X[:,0]),np.median(X[:,1]),np.median(Y[:,0]),np.median(Y[:,1])))
