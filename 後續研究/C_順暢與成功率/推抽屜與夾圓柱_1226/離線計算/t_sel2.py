import sys,math,json,os
sys.path[:0]=['/tmp/claude-1000/s/234175212920/scratchpad/push/new','/home/howardchen/masterthesis/evaluation']
import numpy as np, drawer_scene as D, drawer_reach as R, cyl_reach_map as M, drawer_push as DP, time
D.set_pose(4.8103,10.5603,math.radians(-87.948)); D.set_open(0.2004)
b=np.array([4.123825808604371,10.534886500087643,0.03581734739994175]); T=np.array(R.grasp_T(np.array([4.5486,10.5501,0.457]),math.radians(-88.13),False)); T[2,3]+=0.1
print('LIM',M.LIM.lower,M.LIM.upper); print('M.ik',M.ik(T,b))
for ex in (None,[0.45,-0.9]):
    t=time.time(); p=DP.select_push(T,b,None,0.2004,ex); print(ex,'->',p if p is not None else DP.select_push.why,round(time.time()-t,2),'s')
qo=[0.2160704329431029, 0.37562619481423454, 1.7186649787473574, 0.0, 1.3430314375055055, 1.7868855801714005]
rng=np.random.default_rng(0); bad=0; t=time.time()
for k in range(200):
    b_=b+np.r_[rng.uniform(-.03,.03,2),rng.uniform(-.03,.03)]; T_=np.array(R.grasp_T(np.array([4.5486,10.5501,0.457])+np.r_[rng.uniform(-.02,.02,2),0],math.radians(-88.13+rng.uniform(-4,4)),False)); T_[2,3]+=0.1
    a=M.ik(T_,b_); g=R.DFK.ik_closure_fc(T_,b_,np.array(qo)); ok=g[1]<=1e-4 and g[2]>=.02
    bad+=(a is None)+1000*(not ok)
print('200 random cases: old solver failed',bad%1000,' new seed failed',bad//1000,round(time.time()-t,1),'s')
