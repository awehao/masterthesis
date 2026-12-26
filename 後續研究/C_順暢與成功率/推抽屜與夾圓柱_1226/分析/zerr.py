"""手在圓柱前的上下高度差（mm）與姿態差：合爪前後。用法 zerr.py TAG..."""
import json, sys, numpy as np, math
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for tag in sys.argv[1:]:
    ev=json.load(open(D+tag+'_d2w.json'))['events']; R=np.load(D+tag+'_d2w.npz',allow_pickle=True)['rows']; t=R[:,0]
    ps=[e for e in ev if e['what']=='pick_start'][0]; Tg=np.array(ps['T_grasp'][:3]); tc=[e['t'] for e in ev if e.get('phase')=='CLOSE'][0]; tl=[e['t'] for e in ev if e['what']=='pick_line_start'][0]
    out=[]
    for x in np.r_[np.arange(tl-0.6,tc+1.8,0.3)]:
        i=min(int(np.searchsorted(t,x)),len(t)-1); T=K.fk(R[i,1:10],'link_tcp'); out.append('%+.1f:%.0f'%(x-tc,1e3*(T[2,3]-Tg[2])))
    print(tag,'抓取線',round(tl-tc,2),'| 時刻:高度差mm',' '.join(out))
