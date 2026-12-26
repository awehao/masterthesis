# C 版淨空對原本的 Python 版逐點比：真實姿勢（Isaac 各趟，含門開、抽屜開、手指開度）＋亂改過的姿勢；差多少、判斷有沒有不同、各要多久
import sys,os,time,json,math,numpy as np
E='/home/howardchen/masterthesis/evaluation'; sys.path[:0]=[os.path.dirname(os.path.abspath(__file__)),E]
import door_wbopt as W, door_clear_door_fast as F, door_clear_c as CC, rear_bin as RB, door_exit_ctrl as XE, drawer_scene as DS
Tw=np.load(E+'/runs/m8house_door_full_2/plan.npz')['T_WH_bind']; DS.install(W); G=CC.get(F); assert G
rng=np.random.default_rng(int(sys.argv[1])); runs=[int(x) for x in sys.argv[2].split(',')]; per=int(sys.argv[3]); X=[]
for r in runs:
    Z=np.load(E+'/runs/m8house_d2_unified_%d/log.npz'%r); L=Z['L']; c=[str(v) for v in Z['cols']]; i=rng.choice(len(L),per,replace=False)
    X.append(np.c_[L[i,1:10],np.radians(L[i,c.index('door_deg')]),L[i,c.index('finger1')],L[i,c.index('finger2')]])
X=np.vstack(X); n0=len(X); Y=X.copy(); Y[:,:9]+=rng.normal(0,1,(n0,9))*np.r_[0.15,0.15,0.4,np.full(6,0.35)]*rng.random((n0,1)); Y[:,9]=rng.uniform(0,1.55,n0); Y[:,10:]=rng.uniform(0,0.012,(n0,2)); X=np.vstack([X,Y])
dm=dict(env=0.,base=0.,self=0.,shell_bar=0.,bin=0.,fb=0.); wd=0; vd=0; tp=tc=tpb=tcb=0.0; mn={k:9. for k in dm}
for k,x in enumerate(X):
    if k%7==0: DS.set_open(float(rng.choice([0,0,0.05,0.12,0.2]))); F._NEAR.clear()
    fq=(float(x[10]),float(x[11])) if k%3 else float(x[10]); W.FINGER_Q=fq; W.PHI0=0.0 if k%5 else 0.03
    t0=time.perf_counter(); a=F.clear_door_fast(x[:10],Tw); t1=time.perf_counter(); b=G.clear(x[:10],Tw,fq); t2=time.perf_counter(); tp+=t1-t0; tc+=t2-t1
    for q in ('env','base','self','shell_bar'): d=abs(a[q]-b[q]); dm[q]=max(dm[q],d); mn[q]=min(mn[q],a[q]); vd+=(a[q]<W.THR[q])!=(b[q]<W.THR[q])
    wd+=a['who']!=b['who']
    if a['who']!=b['who'] or abs(a['env']-b['env'])>1e-9: print('不同',k,'真實' if k<n0 else '亂改',a,b,np.round(x,2).tolist())
    cb=RB.box_world(x[:3]); cap=np.inf if k%2 else a['self']; t0=time.perf_counter(); p=RB.bin_dist(x[:9],cap=cap); t1=time.perf_counter(); q=G.bin_dist(x[:9],*cb,cap); t2=time.perf_counter(); tpb+=t1-t0; tcb+=t2-t1
    dm['bin']=max(dm['bin'],abs(min(a['self'],p[0])-min(b['self'],q[0]))); mn['bin']=min(mn['bin'],p[0]); wd+=p[1]!=q[1]
    class O: pass
    o=O(); o.T_WH_bind,o.finger_q=Tw,fq; v=XE.DoorExitCtrl.finger_bar(o,x[:9],float(x[9])); dm['fb']=max(dm['fb'],abs(v-G.finger_bar(x[:9],x[9],Tw,fq))); mn['fb']=min(mn['fb'],v)
n=len(X); print('%d 點（一半真實、一半亂改）｜最大差 %s｜過不過門檻不同 %d 次｜最近的是誰不同 %d 次｜最小值 %s'%(n,{k:'%.0e'%v for k,v in dm.items()},vd,wd,{k:round(v,4) for k,v in mn.items()}))
print('  一點：Python %.2f ms → C %.3f ms；收納盒 %.2f → %.3f ms｜退回 Python %d 次'%(1e3*tp/n,1e3*tc/n,1e3*tpb/n,1e3*tcb/n,G.stats['back']))
