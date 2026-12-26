# 一趟 Isaac 實錄的雷射：加上里程誤差與雷射雜訊，比「只靠輪子」和「雷射修正」的位置誤差
import os,sys,time,math,numpy as np
HERE=os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0,HERE); sys.path.insert(0,'/home/howardchen/masterthesis/後續研究/里程誤差/邊走邊更新')
from scan_odo import ScanOdo,_w; from odo_err import OdoErr
R=int(sys.argv[1]); seed=int(sys.argv[2]) if len(sys.argv)>2 else 0; sr=float(sys.argv[3]) if len(sys.argv)>3 else 0.015
S=np.load('/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/scans.npz'%R)['S']; T=S[:,0]; Q=S[:,1:4]; r=S[:,4:]
rng=np.random.default_rng(seed); r=r+rng.normal(0,sr,r.shape)
o=OdoErr(0.01,0.01,0.005,0,seed,'start'); A=-3.14159; I=2*3.14159/359
so=ScanOdo(A,I); W=[];L=[];t0=time.perf_counter();N=[]
for i in range(len(T)):
    qo=o.step(Q[i],0.1,t=T[i]); W.append(qo); L.append(so.step(qo,r[i])); N.append(so.stat.get('nin',0))
ms=(time.perf_counter()-t0)/len(T)*1e3; W=np.array(W); L=np.array(L); N=np.array(N)
ew=np.hypot(*(W-Q)[:,:2].T)*1000; el=np.hypot(*(L-Q)[:,:2].T)*1000; aw=np.degrees(np.abs(_w(W-Q)[:,2])); al=np.degrees(np.abs(_w(L-Q)[:,2]))
print('趟 %d 種子 %d：%d 張、每張 %.1f ms、關鍵影格 %d'%(R,seed,len(T),ms,len(so.kf)))
for f in (0.25,0.5,0.75,1.0):
    i=int(f*len(T))-1; print('  %5.1f s  只靠輪子 %6.1f mm %5.2f°｜雷射修正 %6.1f mm %5.2f°｜對上 %d 道'%(T[i],ew[i],aw[i],el[i],al[i],N[i]))
np.savez(HERE+'/o_%d_%d.npz'%(R,seed),T=T,Q=Q,W=W,L=L,N=N)
