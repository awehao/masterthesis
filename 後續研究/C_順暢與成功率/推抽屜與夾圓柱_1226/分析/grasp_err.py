"""快速模擬各趟夾圓柱：合爪開始、手指合到位、確認結束時的深度誤差（目標：圓柱在指尖後 7 mm）與左右偏。用法 grasp_err.py 前綴"""
import json, sys, glob, os, numpy as np
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for f in sorted(sum([glob.glob(D+p+'*_d2w.json') for p in sys.argv[1:]],[])):
    tag=os.path.basename(f)[:-9]
    if not os.path.exists(D+tag+'_stub.json'): continue
    ev=json.load(open(f))['events']; R=np.load(D+tag+'_d2w.npz',allow_pickle=True)['rows']; t=R[:,0]; c0=np.array(json.load(open(D+tag+'_stub.json'))['cyl']['xy0'])
    P={}
    for e in ev:
        if e['what']=='pick_phase': P.setdefault(e.get('phase'),e['t'])
    if 'CLOSE' not in P: print(tag,'沒到合爪'); continue
    tc=P['CLOSE']; te=P.get('LIFT',tc+1.5); o=[]
    for x in np.arange(tc-1.0,te+0.01,0.05):
        i=min(int(np.searchsorted(t,x)),len(t)-1); T=K.fk(R[i,1:10],'link_tcp'); e=np.linalg.inv(T)@np.r_[c0,0.55,1]; j=max(i-5,0); v=(R[i,1:3]-R[j,1:3])/max(t[i]-t[j],1e-6); o.append((x-tc,-1e3*e[2]-7.0,1e3*e[1],np.hypot(*v),(R[i,3]-R[j,3])/max(t[i]-t[j],1e-6)))
    o=np.array(o); g=lambda s:o[np.argmin(abs(o[:,0]-s))]; m=o[:,0]>=0.0
    print('%-14s %s 合爪時深度誤差 %+5.1f 左右 %+4.1f 車速 %.3f 轉 %+.2f | 0.35 s 後 %+5.1f／%+4.1f | 合爪到抬起 深度 %+5.1f…%+5.1f 左右 ±%.1f'%(tag,'夾到' if 'LIFT' in P else '沒夾到',g(0)[1],g(0)[2],g(0)[3],g(0)[4],g(0.35)[1],g(0.35)[2],o[m,1].min(),o[m,1].max(),np.abs(o[m,2]).max()))
