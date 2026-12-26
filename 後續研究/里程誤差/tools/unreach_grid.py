# A10 的圓柱位置前後左右各移幾公分（＝家具模型跟里程差幾公分），選位還找不找得到站位；沒有雷射未知點
import sys,time,json,numpy as np
sys.path.insert(0,'/home/howardchen/masterthesis/evaluation')
import cyl_reach_map as CR
from concurrent.futures import ProcessPoolExecutor
c0=np.array([float(x) for x in sys.argv[1].split(',')]); b0=np.array([float(x) for x in sys.argv[2].split(',')]); gn=np.array([float(x) for x in sys.argv[3].split(',')]); part=int(sys.argv[4]); np_=int(sys.argv[5])
G=[(dx,dy) for dx in (-0.04,-0.02,0.0,0.02,0.04) for dy in (-0.04,-0.02,0.0,0.02,0.04)]
CR.set_scan_pts(None)
for i,(dx,dy) in enumerate(G):
    if i%np_!=part: continue
    t=time.perf_counter(); s=CR.select_motm(c0+[dx,dy],b0,0.10,goal_next=gn)
    print(json.dumps(dict(dx=dx,dy=dy,ok=s is not None,side=None if s is None else s['side'],th=None if s is None else round(s['base'][2],3),sig=None if s is None else round(s['sigma_min'],4),env=None if s is None else round(s['env_min'],4),ms=round((time.perf_counter()-t)*1e3))),flush=True)
