# same measure as yawswing.py for quick trips: python3 yawswing_q.py [-v] TAG…
import json,sys,os,numpy as np
V='-v' in sys.argv; T_=[x for x in sys.argv[1:] if x!='-v']; B='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for tag in T_:
    try:
        J=json.load(open(B+tag+'_d2w.json')); ev=J['events']; Z=np.load(B+tag+'_d2w.npz',allow_pickle=True); L=Z['rows']; t=L[:,0]
    except Exception as x: print(tag,'讀不到',x); continue
    a=[e for e in ev if e['what']=='pick_start']; b=[e['t'] for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE']
    if not a or not b: print(tag,'沒有'); continue
    bg=a[0]['base_goal']; a,b=a[0]['t'],b[0]; T=np.arange(a,b,0.05); K=np.ones(5)/5
    y=np.interp(T,t,np.unwrap(L[:,3])); s=np.sign(y[-1]-y[0]) or 1.0; z=s*y; wrong=float((np.maximum.accumulate(z)-z).max())
    Q=np.stack([np.convolve(np.interp(np.arange(a-1,b+1,0.05),t,L[:,j]),K,'valid') for j in range(4,10)],1); J_=np.diff(Q,3,axis=0)/0.05**3; ja=float(np.sqrt((J_**2).sum(1).mean()))
    print('%-8s 轉錯 %4.0f° 淨轉 %4.0f° 手臂急動 %5.2f 時間 %.1f'%(tag,np.degrees(wrong),np.degrees(y[-1]-y[0]),ja,b-a))
    if V:
        for q in np.arange(a,b,0.5):
            j=int(np.searchsorted(t,q)); print('    +%.1f xy %.3f %.3f yaw %.3f（離抓取朝向 %+.2f）'%(q-a,L[j,1],L[j,2],L[j,3],(L[j,3]-bg[2]+np.pi)%(2*np.pi)-np.pi))
