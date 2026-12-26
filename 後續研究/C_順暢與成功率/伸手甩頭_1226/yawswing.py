# reach for the cylinder: how far does the car's heading go the wrong way (against the net turn), and how big is the arm jerk in that part
import json,sys,numpy as np,glob
R=[json.loads(l) for l in open('/home/howardchen/masterthesis/後續研究/C_順暢與成功率/isaac_1226_定案/isaac.jsonl') if l.strip()]
out=[]
for r in R:
    D='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'%r['run']
    try: ev=json.load(open(D+'d2_d2w.json'))['events']; L=np.load(D+'log.npz')['L']
    except Exception as x: continue
    a=[e['t'] for e in ev if e['what']=='pick_start']; b=[e['t'] for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE']
    if not a or not b: continue
    a,b=a[0],b[0]; t=L[:,0]; m=(t>=a)&(t<b); T=np.arange(a,b,0.05); K=np.ones(5)/5
    y=np.interp(T,t,np.unwrap(L[:,3])); s=np.sign(y[-1]-y[0]) or 1.0; z=s*y; wrong=float((np.maximum.accumulate(z)-z).max())   # biggest set-back against the net direction
    over=float(max(z.max()-z[-1],0.0))
    Q=np.stack([np.convolve(np.interp(np.arange(a-1,b+1,0.05),t,L[:,j]),K,'valid') for j in range(4,10)],1); J=np.diff(Q,3,axis=0)/0.05**3; ja=float(np.sqrt((J**2).sum(1).mean()))
    w=np.abs(np.gradient(np.convolve(y,K,'valid'),0.05)).max()
    out.append((np.degrees(wrong),np.degrees(over),np.degrees(y[-1]-y[0]),w,ja,r['group'],r['lay']+str(r['seed']),r['run'],b-a))
for g in ('O','C19','C20','C21','C23','C24'):
    v=[o for o in out if o[5]==g]
    if v: print('%-4s n %2d 轉錯方向 中位 %.0f° 最大 %.0f° | 手臂急動 平均 %.2f 最大 %.2f | 時間 %.1f'%(g,len(v),np.median([o[0] for o in v]),max(o[0] for o in v),np.mean([o[4] for o in v]),max(o[4] for o in v),np.mean([o[8] for o in v])))
print('worst'); 
for o in sorted(out,reverse=True)[:14]: print('  轉錯 %.0f° 過頭 %.0f° 淨轉 %.0f° 轉速峰 %.2f 手臂急動 %.2f  %s %s 第 %d 趟'%(o[0],o[1],o[2],o[3],o[4],o[5],o[6],o[7]))
