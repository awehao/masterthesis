"""開車時左右擺動的幅度：分清楚是路線要轉彎（大）還是小抖動（小）。用法：flip_amp.py <趟號,趟號,…>（Isaac 的 m8house_d2_unified_<N>）"""
import json,sys,numpy as np
R='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'
def ext(p,th):
    out=[];hi=lo=p[0];ih=il=0;d=0
    for i in range(1,len(p)):
        if d>=0 and p[i]>hi: hi=p[i]; ih=i
        if d<=0 and p[i]<lo: lo=p[i]; il=i
        if d>=0 and hi-p[i]>th: out.append(ih); d=-1; lo=p[i]; il=i
        elif d<=0 and p[i]-lo>th: out.append(il); d=1; hi=p[i]; ih=i
    return out
tot={}
for N in map(int,sys.argv[1].split(',')):
    d=json.load(open(R%N+'d2_d2w.json')); ev=d['events']; L=np.load(R%N+'log.npz')['L'][:,:10]; t=L[:,0]
    drive=np.zeros(len(t),bool); ph=[(e['t'],e.get('phase')) for e in ev if e['what']=='pick_phase']+[(e['t'],'P') for e in ev if e['what']=='release_committed']+[(e['t'],'A') for e in ev if e['what']=='pick_start']
    ph.sort(key=lambda x:x[0]); ph.append((t[-1],None))
    for (a,n),(b,_) in zip(ph[:-1],ph[1:]):
        if n in ('RETURN','P'): drive|=(t>=a)&(t<b)
    v=np.gradient(L[:,1:3],t,axis=0); c,s=np.cos(L[:,3]),np.sin(L[:,3]); vy=-s*v[:,0]+c*v[:,1]; dt=np.gradient(t)
    A=[];tt=[]
    idx=np.nonzero(np.diff(np.r_[0,drive.astype(int),0]))[0].reshape(-1,2)
    for a,b in idx:
        p=np.cumsum(vy[a:b]*dt[a:b]); e=ext(p,0.005)
        A+= [abs(p[j]-p[i]) for i,j in zip(e[:-1],e[1:])]; tt+=[t[a+j]-t[a+i] for i,j in zip(e[:-1],e[1:])]
    A=np.array(A); tt=np.array(tt); sp=np.hypot(*v.T)[drive]
    print('%d 開車 %.0f 秒；左右擺動一次的幅度：<1 cm %d 次、1–2 cm %d、2–5 cm %d、5–20 cm %d、>20 cm %d；小於 2 cm 的那些每次隔 %.1f 秒'%(N,drive.sum()*0.01,(A<0.01).sum(),((A>=0.01)&(A<0.02)).sum(),((A>=0.02)&(A<0.05)).sum(),((A>=0.05)&(A<0.2)).sum(),(A>=0.2).sum(),np.median(tt[A<0.02]) if (A<0.02).any() else -1))
