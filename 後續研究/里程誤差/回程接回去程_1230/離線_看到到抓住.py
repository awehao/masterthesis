"""從看到抽屜把手到抓住它（約 10 秒），光達修正的位置漂多少（只有這段差會讓手伸太深或歪掉）。用法：離線_看到到抓住.py <做法…>"""
import sys, json, numpy as np
import 離線 as O
from multiprocessing import Pool
import os
CYL=os.environ.get('CYL')=='1'
O.ev=lambda T:({'看':T['attach_cyl'][0]-14,'抓':T['attach_cyl'][0]} if CYL else {'看':T['drawer_pose'][0],'抓':T['attach_drawer'][0]})
class Old12(O.Old): N,R=12,1.6
class Old8R2(O.Old): N,R=8,2.2
class Near8(O.SO.ScanOdo): KF_N=8
O.V.update(先用舊的12張=Old12,先用舊的8張遠一點=Old8R2,最近8張=Near8)
if __name__=='__main__':
    F=[r['run'] for r in map(json.loads,open(O.M+'後續研究/E_整機協調比較/新情況40種_1228/isaac.jsonl')) if r['group']=='NM' and r['verdict'].startswith('OK')]; F=[f for f in F if 'drawer_pose' in O.times(O.M+'evaluation/runs/m8house_d2_unified_%d/'%f)]
    with Pool(2) as p: R=p.map(O.one,[(r,9000+10*r,n) for r in F for n in sys.argv[1:]],chunksize=1)
    for n in sys.argv[1:]:
        X=1e3*np.array([np.array(r[3]['抓'])[:2]-np.array(r[3]['看'])[:2] for r in R if r[2]==n]); print('%s n=%d 伸手方向 標準差 %.1f 最大 %.1f 超過 5 mm %d｜左右 標準差 %.1f 最大 %.1f 超過 5 mm %d'%(n,len(X),X[:,0].std(),abs(X[:,0]).max(),(abs(X[:,0])>5).sum(),X[:,1].std(),abs(X[:,1]).max(),(abs(X[:,1])>5).sum()))
