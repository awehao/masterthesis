import sys, math, numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
tag,t0,t1,dt=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),float(sys.argv[4])
z=np.load(D+tag+'_d2w.npz',allow_pickle=True); r=z['rows'].astype(float); T=r[:,0]
print(tag,'t | x y yaw | 車體 vx vy w | 世界速度 方向 | 手臂關節速率最大')
for t in np.arange(t0,t1,dt):
    a,b=np.searchsorted(T,[t,t+dt]); 
    if b<=a: continue
    p=r[a,1:4]; v=(r[min(b,len(r)-1),1:3]-r[a,1:3])/dt; u=r[a:b,11:14].mean(0); qd=np.abs((r[min(b,len(r)-1),4:10]-r[a,4:10])/dt).max()
    print('%6.2f | %6.3f %6.3f %6.1f | %5.2f %5.2f %5.1f | %.3f %4.0f | %.2f'%(t,p[0],p[1],math.degrees(p[2]),u[0],u[1],math.degrees(u[2]),np.hypot(*v),math.degrees(math.atan2(v[1],v[0])),qd))
