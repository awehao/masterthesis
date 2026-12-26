"""Isaac：合爪那一刻手的高度差／深度差，用實測關節角（含重力下垂）。"""
import json, sys, numpy as np, math
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
for r in sys.argv[1:]:
    D='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/'%r
    ev=json.load(open(D+'d2_d2w.json'))['events']; R=np.load(D+'d2_d2w.npz',allow_pickle=True)['rows']; t=R[:,0]
    ps=[e for e in ev if e['what']=='pick_start'][0]; Tg=np.array(ps['T_grasp'][:3]); cl=[e for e in ev if e.get('phase')=='CLOSE'][0]; tc=cl['t']; tl=[e['t'] for e in ev if e['what']=='pick_line_start'][0]
    out=[]
    for x in np.r_[np.arange(tl-0.6,tc+1.5,0.4)]:
        i=min(int(np.searchsorted(t,x)),len(t)-1); T=K.fk(R[i,1:10],'link_tcp'); out.append('%+.1f:%.0f'%(x-tc,1e3*(T[2,3]-Tg[2])))
    print(r,'抓取線到合爪 %.2f s'%(tc-tl),'ep',cl.get('ep_mm'),'| 高度差',' '.join(out))
