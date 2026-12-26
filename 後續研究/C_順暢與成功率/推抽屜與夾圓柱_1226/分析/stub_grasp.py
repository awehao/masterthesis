"""快速模擬一趟：夾圓柱前後的位置誤差、車速、手臂抖動集中在哪裡。用法 stub_grasp.py TAG..."""
import json, sys, numpy as np
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for tag in sys.argv[1:]:
    ev=json.load(open(D+tag+'_d2w.json'))['events']; d=np.load(D+tag+'_d2w.npz',allow_pickle=True); R=d['rows']; c=[str(x) for x in d['cols']]; t=R[:,0]
    P=[(e['t'],e.get('phase') or e['what'],{k:v for k,v in e.items() if k not in('t','what','phase','n')}) for e in ev if e['what'] in('pick_phase','pick_start','pick_reach_clear','pick_grasped','pick_bind','pick_binned')]
    print('==',tag)
    for p in P[:12]: print('  %.2f %s %s'%(p[0],p[1],str(p[2])[:230]))
    q=R[:,4:10]; dt=np.median(np.diff(t)); 
    a=np.arange(len(t)); 
    # 每 0.05 s 取樣，三階差分
    T=np.arange(t[0],t[-1],0.05); Q=np.stack([np.interp(T,t,q[:,j]) for j in range(6)],1); J=np.diff(Q,3,axis=0)/0.05**3; jm=np.sqrt((J**2).sum(1))
    tc=[p[0] for p in P if p[1]=='CLOSE'][0]
    print('  合爪 %.2f；各 1 s 的手臂 jerk rms：'%tc, ' '.join('%+d:%.1f'%(k,np.sqrt((jm[(T[:-3]>=tc+k)&(T[:-3]<tc+k+1)]**2).mean())) for k in range(-10,8)))
