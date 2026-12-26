import sys,math,json
sys.path[:0]=['/tmp/claude-1000/s/234175212920/scratchpad/push/new','/home/howardchen/masterthesis/evaluation']
import numpy as np, drawer_scene as D, drawer_reach as R, cyl_reach_map as M, door_fast_kin as DFK, time
D.set_pose(4.8103,10.5603,-1.535); D.set_open(0.2004)
b=np.array([4.1238,10.5349,0.0358]); c=np.array([4.5486,10.5501,0.457])
for yaw_deg in (float(sys.argv[1]),):
  for fl in (False,True):
    T=R.grasp_T(c,math.radians(yaw_deg),fl); Tl=T.copy(); Tl[2,3]+=float(sys.argv[2])
    for nm,TT in (('grasp',T),('lift',Tl)):
        t0=time.time(); a=M.ik(TT,b); t1=time.time(); g=R.ik_branch(TT,b,0.05); t2=time.time(); g2=R.ik_branch(TT,b,0.15)
        print(fl,nm,'M.ik',None if a is None else (np.round(a[0],2).tolist(),round(a[2],3)),'%.1fms'%((t1-t0)*1e3),'branch',None if g is None else (np.round(g[0],2).tolist(),round(g[1],3)),'%.1fms'%((t2-t1)*1e3),g2 is not None)
