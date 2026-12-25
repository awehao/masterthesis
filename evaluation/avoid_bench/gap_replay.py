#!/usr/bin/env python3
"""把 Gazebo 錄包重播給 gap_block.py：會不會觸發、牆畫在哪、縫多寬。用法：source /opt/ros/jazzy/setup.bash 後 gap_replay.py <錄包資料夾>（約 1.5 秒）。只重播，不會改變車的路（觸發後牆就清掉，看會觸發幾次）。"""
import sys,math,numpy as np
sys.path[:0]=['/home/howardchen/masterthesis/evaluation']
import rosbag2_py, gap_block as GB
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import LaserScan
bag=sys.argv[1]; r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/scan','/plan','/odom','/model/omni_bot/pose']+[f'/model/dyn_obs_{i}/pose' for i in range(10)]))
q=od=None; path=None; tp_=0.; ped={}; gb=GB.GapBlock(); n=0; t0=None; last=0; hist=[]
yaw=lambda o: math.atan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y**2+o.z**2))
while r.has_next():
    tp,d,ns=r.read_next()
    if tp=='/odom':
        m=deserialize_message(d,Odometry); p=m.pose.pose; od=(p.position.x,p.position.y,yaw(p.orientation))
        if q is None or not isinstance(q,list): q=od
    elif tp=='/model/omni_bot/pose':
        m=deserialize_message(d,PoseStamped).pose; q=[m.position.x,m.position.y,yaw(m.orientation)]
    elif tp=='/plan':
        m=deserialize_message(d,Path); path=np.array([[a.pose.position.x,a.pose.position.y] for a in m.poses]); tp_=ns*1e-9
    elif tp.startswith('/model/dyn'):
        p=deserialize_message(d,PoseStamped).pose.position; k=tp.split('/')[2]; t=ns*1e-9
        o=ped.get(k); ped[k]=(t,p.x,p.y) if o is None or t-o[0]>0.3 else o; 
        if o is not None and t-o[0]>0.3: ped[k]=(t,p.x,p.y, math.hypot(p.x-o[1],p.y-o[2])/(t-o[0]))
    elif tp=='/scan' and q is not None and path is not None and len(path)>1:
        n+=1
        if n%5: continue
        m=deserialize_message(d,LaserScan); t=ns*1e-9; t0=t0 or t; rg=np.asarray(m.ranges,float); b=np.degrees(m.angle_min+m.angle_increment*np.arange(len(rg)))%360
        bl=np.any([np.minimum((b-c)%360,360-(b-c)%360)<=10 for c in (45,135,225,315)],axis=0)
        P=[(v[1],v[2]) for v in ped.values() if len(v)>3 and v[3]>0.08]
        X=GB.static_pts(q,rg,m.angle_min,m.angle_increment,P,blind=bl)
        if gb.update(t,q,path[-1],path,tp_,X,P): print('觸發',round(t-t0,1),gb.log[-1]); gb.walls=[]
        if t-last>12:
            last=t; g=path[-1]; c=np.hypot(X[:,0]-q[0],X[:,1]-q[1]).min() if len(X) else 9
            print('%5.1f 車 (%.2f,%.2f) 離目標 %.2f 最近靜物 %.2f 最近走動的人 %.2f 路徑 %d 點 %.1f s 前'%(t-t0,q[0],q[1],math.hypot(g[0]-q[0],g[1]-q[1]),c,min([math.hypot(p[0]-q[0],p[1]-q[1]) for p in P] or [99]),len(path),t-tp_))
