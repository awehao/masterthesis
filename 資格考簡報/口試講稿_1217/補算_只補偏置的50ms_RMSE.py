"""補算：只補偏置（直接積分＋偏置）的 50 ms RMSE；同論文表的測試段、同算法。"""
import json, math, numpy as np
R='/home/howardchen/masterthesis/evaluation/results/m0/'
S=json.load(open('/home/howardchen/masterthesis/預口試論文/第四章_最新實驗重整版/data/experiment_snapshot.json'))['m0']
DT,H,AL=0.01,5,0.09501
ld=lambda n:{k:v for k,v in np.load(R+n+'/m0.npz').items()}
def windows(r):
    q,s,u=r['q'],r['s'],r['u_eff']; n=len(q)
    for i in range(n-H):
        yield i,q,s,u
def pred(r,mode,b=None,c=None):
    E=[]
    for i,q,s,u in windows(r):
        di=q[i]+DT*u[i:i+H].sum(0)
        if mode=='direct': p=di
        elif mode=='direct_c': p=di+c
        elif mode=='direct_5b': p=di+H*b
        else:
            qq=q[i].copy(); ss=(s[i-1] if i>0 else s[0]).copy()
            for k in range(H):
                ss=ss+DT*u[i+k]; qq=qq+AL*(ss-qq)+(b if mode=='sp_b' else 0)
            p=qq
        E.append(p-q[i+H])
    E=np.asarray(E); return 1e3*np.sqrt((E**2).mean(0))
out={}
for g,tag in (('folded','收合'),('middle','中間'),('extended','伸展')):
    tr=ld(g+'_r0'); q,s=tr['q'],tr['s']
    b=((q[1:]-q[:-1])-AL*(s[:-1]-q[:-1])).mean(0)          # 固定 α 的設定點模型偏置（每物理步）
    c=np.mean([q[i+H]-q[i]-DT*tr['u_eff'][i:i+H].sum(0) for i in range(len(q)-H)],0)   # 直接積分專用偏置（每 50 ms，訓練段）
    rows={}
    for m in ('direct','sp0','sp_b','direct_c','direct_5b'):
        v=np.concatenate([pred(ld(f'{g}_r{k}'),m,b,c) for k in (2,3)])
        rows[m]=(v.mean(),v.max())
    out[tag]=rows
    print(tag,'b 與論文差',np.abs(b-np.array(S[g]['bias'])).max())
    for m,(a,w) in rows.items(): print(f'  {m:10s} {a:6.2f} / {w:6.2f}')
print('論文：直接 ',[(round(S[g]['summary']['direct']['mean_mrad'],2),round(S[g]['summary']['direct']['worst_mrad'],2)) for g in ('folded','middle','extended')])
print('論文：零偏 ',[(round(S[g]['summary']['no_bias']['mean_mrad'],2),round(S[g]['summary']['no_bias']['worst_mrad'],2)) for g in ('folded','middle','extended')])
print('論文：區偏 ',[(round(S[g]['summary']['regional_bias']['mean_mrad'],2),round(S[g]['summary']['regional_bias']['worst_mrad'],2)) for g in ('folded','middle','extended')])
