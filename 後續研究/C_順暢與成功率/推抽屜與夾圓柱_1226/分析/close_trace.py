"""一趟 Isaac 夾圓柱前後每 0.05 s：圓柱在指尖後幾 mm、左右偏、車速（世界／沿手指方向）、車頭轉速、命令車速。"""
import json, sys, numpy as np
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
E='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/'
n=sys.argv[1]; ev=json.load(open(E%n+'d2_d2w.json'))['events']; r=json.load(open(E%n+'result.json')); G=np.array(r['cyl']['log']); L=np.load(E%n+'log.npz',allow_pickle=True); C=[str(x) for x in L['cols']]; L=L['L']
if len(sys.argv)<3: print(C)
P={}
for e in ev:
    if e['what'] in('pick_phase','pick_start'): P.setdefault(e.get('phase') or e['what'],e['t'])
tc,tk=P['CLOSE'],P.get('CONFIRM'); p0=np.array(r['cyl']['xy0']); print(n,'合爪',tc,'確認',tk,'提起',P.get('LIFT'))
ce=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE'][0]; print({k:v for k,v in ce.items() if k not in('n',)})
for t in np.arange(tc-1.0,tc+1.31,0.1):
    i=min(np.searchsorted(L[:,0],t),len(L)-1); g=G[min(np.searchsorted(G[:,0],t),len(G)-1)]; T=K.fk(L[i,1:10],'link_tcp'); a=np.linalg.inv(T)@np.r_[g[1:3],0.55,1]; a0=np.linalg.inv(T)@np.r_[p0,0.55,1]
    j=max(i-10,0); dt=max(L[i,0]-L[j,0],1e-6); v=(L[i,1:3]-L[j,1:3])/dt; w=(L[i,3]-L[j,3])/dt; z=T[:2,2]; z=z/np.hypot(*z)
    print('  t%+.1f 圓柱在指尖後 %5.1f（原位 %5.1f）左右 %5.1f mm | 車速 %.3f，往手反方向 %+.3f m/s，轉 %+.2f rad/s | 圓柱移動 %.1f mm'%(t-tc,-1e3*a[2],-1e3*a0[2],1e3*a[1],np.hypot(*v),-v@z,w,1e3*np.hypot(*(g[1:3]-p0))))
