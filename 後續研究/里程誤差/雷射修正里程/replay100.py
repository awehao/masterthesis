# 用一趟 Isaac 的 100 Hz 底盤紀錄＋雷射，照正式接法跑 LaserOdo：控制端看到的位置誤差、抓取點誤差，和「多出來的速度抖動」（控制器用位置和速度回授，修正不能抖）
# 用法：replay100.py <抽樣編號,…> <趟號…>
import os, sys, math, numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[HERE, HERE+'/../邊走邊更新']
from odo_laser import LaserOdo, _T; from odo_err import OdoErr; from scan_odo import ScanOdo, _w; import rel_err as RE
for kv in os.environ.get('SO','').split(): k,v=kv.split('='); C_=ScanOdo if hasattr(ScanOdo,k) else LaserOdo; setattr(C_,k,type(getattr(C_,k))(float(v)))
for R in map(int,sys.argv[2:]):
    L=np.load(RE.B%R+'log.npz'); Z=L['L']; c=[str(x) for x in L['cols']]; S=np.load(RE.B%R+'scans.npz')['S']; Tm=S[:,0]; win=RE.windows(R)
    iq=1 if len(c)<2 else c.index('qx') if 'qx' in c else 1
    for sd in map(int,sys.argv[1].split(',')):
        o=LaserOdo(OdoErr(0.01,0.01,0.005,0,sd,'start'),-math.pi,2*math.pi/359,sd); O=[]; k=0; wo=OdoErr(0.01,0.01,0.005,0,sd,'start'); W=np.array([wo.step(row[iq:iq+3],0.01) for row in Z])   # W：只靠輪子（對照）
        for row in Z:
            t,q=row[0],row[iq:iq+3]; O.append(o.step(q,0.01,t=t))
            while k<len(Tm) and Tm[k]<=t+1e-6: o.scan(S[k,4:],t); k+=1
        O=np.array(O); Q=Z[:,iq:iq+3]; T=Z[:,0]; out=[]
        for nm,a,b,h in win:
            i,j=[min(int(np.searchsorted(T,x)),len(T)-1) for x in (a,b)]; p=np.r_[h,1.0]
            e=(np.linalg.inv(_T(O[j]))@_T(O[i])@np.linalg.inv(_T(Q[i]))@p-np.linalg.inv(_T(Q[j]))@p)[:2]*1000; out.append('%s %.1f'%(nm,np.hypot(*e)))
        # 速度抖動：50 ms 差分的車身速度，跟真的差多少
        def vb(X): d=X[5:]-X[:-5]; h=X[:-5,2]; return np.c_[np.cos(h)*d[:,0]+np.sin(h)*d[:,1],-np.sin(h)*d[:,0]+np.cos(h)*d[:,1],_w(d[:,2])]/0.05
        dw=vb(W)-vb(Q); dl=vb(O)-vb(W); dv=vb(O)-vb(Q); rs=lambda d: np.sqrt((d[:,:2]**2).sum(1).mean())*1000
        print('    速度差 rms mm/s：輪子自己的雜訊 %.1f；雷射修正多出來的 %.1f（角速度 %.2f °/s）'%(rs(dw),rs(dl),np.degrees(np.sqrt((dl[:,2]**2).mean()))))
        print('%d/%d '%(R,sd),'、'.join(out),'mm｜速度差 rms %.1f mm/s、%.2f °/s；95%% %.1f mm/s｜每張 %.2f ms'%(np.sqrt((dv[:,:2]**2).sum(1).mean())*1000,np.degrees(np.sqrt((dv[:,2]**2).mean())),np.percentile(np.hypot(*dv[:,:2].T),95)*1000,np.median(o.ms)),flush=True)
