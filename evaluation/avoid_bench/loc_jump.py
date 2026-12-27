"""找定位跳掉的時刻：/amcl_pose、EKF 對 /odom（模擬裡是真值）的誤差突然增加 0.5 m 以上。用法：loc_jump.py n1_warehouse,17,avgz8,TPA …"""
import sys,csv,math,json,numpy as np
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
for a in sys.argv[1:]:
    l,k,b,c=a.split(',')
    row=next(csv.DictReader(open(f'evaluation/results/{b}/{l}_crossing_k{k}_{c}.csv')))
    r=SequentialReader(); r.open(StorageOptions(uri=row['bag'],storage_id=''),ConverterOptions('cdr','cdr'))
    ty={t.name:t.type for t in r.get_all_topics_and_types()}
    print('==',l,k,[t for t in ty if any(s in t for s in('amcl','ekf','pose','tf','odom'))])
    od=[];am=[];t0=None
    want={t:get_message(ty[t]) for t in('/odom','/amcl_pose','/plan','/ekf_pose','/odometry/filtered','/ekf/pose') if t in ty}
    ek=[]
    y=lambda q:2*math.atan2(q.z,q.w)
    while r.has_next():
        tp,d,w=r.read_next()
        if tp not in want: continue
        m=deserialize_message(d,want[tp]); w*=1e-9
        if tp=='/plan':
            if t0 is None: t0=w
        else:
            p=m.pose.pose if hasattr(m.pose,'pose') else m.pose
            v=(w,p.position.x,p.position.y,y(p.orientation))
            if tp=='/odom': od.append(v)
            elif tp=='/amcl_pose': am.append(v+(m.pose.covariance[0],m.pose.covariance[7],m.pose.covariance[35]))
            else: ek.append(v)
    od=np.array(od); 
    for nm,X in(('amcl',np.array(am)),('ekf',np.array(ek))):
        if not len(X): continue
        ex=np.hypot(X[:,1]-np.interp(X[:,0],od[:,0],od[:,1]),X[:,2]-np.interp(X[:,0],od[:,0],od[:,2]))
        J=np.where(np.diff(ex)>0.5)[0]
        print(nm,'n',len(X),'first big jumps:'); 
        for j in J[:3]:
            for q in range(max(0,j-3),min(len(X),j+4)): print(f'   {X[q,0]-t0:6.2f}s err={ex[q]:.2f} '+(f'cov=({X[q,4]:.3f},{X[q,5]:.3f},{X[q,6]:.3f})' if nm=='amcl' else ''))
            print('   --')
