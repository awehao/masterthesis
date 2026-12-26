"""快速模擬：夾圓柱合爪前後每 0.1 s 的圓柱相對指尖位置（深度、左右）、車速、瞄準補償。用法 stub_close.py TAG [前 s] [後 s]"""
import json, sys, numpy as np
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
tag=sys.argv[1]; a_=float(sys.argv[2]) if len(sys.argv)>2 else 2.0; b_=float(sys.argv[3]) if len(sys.argv)>3 else 1.5
ev=json.load(open(D+tag+'_d2w.json'))['events']; R=np.load(D+tag+'_d2w.npz',allow_pickle=True)['rows']; t=R[:,0]; st=json.load(open(D+tag+'_stub.json')); c0=np.array(st['cyl']['xy0']); print(tag,'圓柱真值',c0.round(4),[k for k in st['cyl']])
for e in ev:
    if e['what'] in('pick_phase','pick_start','pick_reach_clear','pick_reach_hold','pick_stop','pick_flow_missed','flow_pull') and not(e['what']=='flow_pull'): print('  %.2f %s %s'%(e['t'],e.get('phase') or e['what'],str({k:v for k,v in e.items() if k not in('t','what','phase','ctrl_t','n')})[:260]))
    if e.get('phase') in('LIFT',) or e['what']=='pick_stop': break
tc=[e['t'] for e in ev if e.get('phase')=='CLOSE'][0]
for x in np.arange(tc-a_,tc+b_,0.1):
    i=min(int(np.searchsorted(t,x)),len(t)-1); T=K.fk(R[i,1:10],'link_tcp'); e=np.linalg.inv(T)@np.r_[c0,0.55,1]; j=max(i-5,0); v=(R[i,1:3]-R[j,1:3])/max(t[i]-t[j],1e-6); w=(R[i,3]-R[j,3])/max(t[i]-t[j],1e-6)
    print('  %+.1f 圓柱在指尖後 %6.1f mm 左右 %5.1f mm | 車(%.3f,%.3f,%.1f°) 速 %.3f 轉 %+.2f 命令 %s'%(x-tc,-1e3*e[2],1e3*e[1],R[i,1],R[i,2],np.degrees(R[i,3]),np.hypot(*v),w,np.round(R[i,11:14],3)))
