# is ik_closure_fc safe when two threads call it at the same time?
import sys,math,threading,time
sys.path[:0]=['/home/howardchen/masterthesis/evaluation']
import numpy as np, drawer_scene as D, drawer_reach as R, cyl_reach_map as M, door_fast_kin as DFK
D.set_pose(4.8103,10.5603,-1.535); D.set_open(0.2004)
b=np.array([4.1238,10.5349,0.0358]); T=R.grasp_T(np.array([4.5486,10.5501,0.457]),math.radians(-88.13),False); T[2,3]+=0.1
stop=[False]; other=np.array([4.0,10.2,0.5])
def busy():
    n=0
    while not stop[0]:
        M.K.fk(np.r_[other,np.random.rand(6)],'link_tcp'); DFK.ik_closure_fc(T,other,np.random.rand(6)); n+=1
    print('busy calls',n)
def run(n): 
    f=0
    for _ in range(n):
        if M.ik(T,b) is None: f+=1
    return f
print('alone fails',run(300)); th=threading.Thread(target=busy); th.start(); print('with another thread fails',run(300)); stop[0]=True; th.join()
