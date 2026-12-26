"""Isaac 各趟夾圓柱合爪那一刻：圓柱在指尖後幾 mm、左右偏幾 mm、車速。"""
import json, sys, numpy as np
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
E='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/'
for n in sys.argv[1:]:
    try:
        ev=json.load(open(E%n+'d2_d2w.json'))['events']; r=json.load(open(E%n+'result.json')); G=np.array(r['cyl']['log']); L=np.load(E%n+'log.npz',allow_pickle=True)['L']
    except Exception as x: print(n,'讀不到',repr(x)[:60]); continue
    P={}
    for e in ev:
        if e['what'] in('pick_phase','pick_start'): P.setdefault(e.get('phase') or e['what'],e['t'])
    tc,tk,tl=P.get('CLOSE'),P.get('CONFIRM'),P.get('LIFT'); p0=np.array(r['cyl']['xy0']); o=[]
    for t in np.arange(tc-0.3,(tl or tc+1.0)+0.01,0.05):
        i=min(np.searchsorted(L[:,0],t),len(L)-1); g=G[min(np.searchsorted(G[:,0],t),len(G)-1)]; T=K.fk(L[i,1:10],'link_tcp'); e=np.linalg.inv(T)@np.r_[g[1:3],0.55,1]; e0=np.linalg.inv(T)@np.r_[p0,0.55,1]; j=max(i-10,0); v=np.hypot(*(L[i,1:3]-L[j,1:3]))/max(L[i,0]-L[j,0],1e-6); o.append((t-tc,-1e3*e0[2],1e3*e0[1],-1e3*e[2],v))
    o=np.array(o); m=o[:,0]>=-0.01; c=o[m&(o[:,0]<=(tk or tc+0.6)-tc+0.05)]
    print('%s 合爪期間：圓柱在 TCP 後 最淺 %.1f mm（原位算）、實際 %.1f；左右偏最大 %.1f；車速 合爪開始 %.3f → 結束 %.3f m/s'%(n,c[:,1].min(),c[:,3].min(),np.abs(c[:,2]).max(),c[0,4],c[-1,4]))
