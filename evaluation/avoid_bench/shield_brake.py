"""Shield 縮小後還停得住嗎：關掉 CBF 與會車層，直直開向一面牆／一個突然出現的箱子，量最小距離。用真的 Shield＋守衛＋底盤延遲模型。"""
import sys; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import lockstep as L, numpy as np, math
from fake_ros import Bus
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import fake_ros
def go(alpha,d0,v0,tau_b=0.10,lag=1,noise=0.01,scan_every=2,ang=0.0,pop=None,seed=0,yawrate=0.0):
    r=np.random.default_rng(seed); Bus.reset()
    Bus.params=dict(scan_safety_shield=dict(wheel_rows=True,wheel_dt=0.045,final_cmd_topic='/cmd_vel',cmd_out_topic='/cmd_vel_smoothed',alpha=alpha,d0=d0),wheel_limit_guard=dict(v_xy_max=0.26,assume_stopped_at_start=True))
    Bus.pose_fn=staticmethod(lambda:(0,0,0)); s,g=L.ScanSafetyShield(),L.WheelLimitGuard(); Bus.timers=[]; out=[np.zeros(3)]*3; Bus.taps['/cmd_vel']=lambda m:out.append(np.array([m.linear.x,m.linear.y,m.angular.z]))
    x=np.zeros(3); v=np.zeros(3); up=np.zeros(3); wall=1.0 if pop is None else 9.0; mn=9; A=np.linspace(-math.pi,math.pi,360,endpoint=False)
    for i in range(240):
        Bus.t=t=1+0.05*i
        for _ in range(2):
            v+=(1-math.exp(-0.025/tau_b))*(up-v); x[:2]+=0.025*np.array([math.cos(x[2])*v[0]-math.sin(x[2])*v[1],math.sin(x[2])*v[0]+math.cos(x[2])*v[1]]); x[2]+=0.025*v[2]
        up=out[-lag].copy()
        if pop is not None and wall==9.0 and t>3.0: wall=x[0]+0.30+pop
        if i%scan_every==0:
            c=np.cos(A+x[2]); rg=np.where(c>1e-3,(wall-x[0])/np.maximum(c,1e-3),20.0)+r.normal(0,noise,360); rg=np.where((rg<10),rg,np.inf)
            m=LaserScan(); m.header.frame_id='lidar_link'; m.header.stamp=fake_ros._Clock().now().to_msg(); m.angle_min=-math.pi; m.angle_increment=2*math.pi/360; m.angle_max=math.pi; m.range_min=0.12; m.range_max=10.0; m.ranges=rg.astype(np.float32).tolist(); s._scan_cb(m)
        w=Twist(); w.linear.x=v0*math.cos(ang-x[2]); w.linear.y=v0*math.sin(ang-x[2]); w.angular.z=yawrate; s._cmd_cb(w); g._tick(); mn=min(mn,wall-x[0]-0.30)
    return mn,wall-x[0]-0.30
for nm,a,d in (('現在 α2 d0 0.05',2.0,0.05),('縮小 α6 d0 0',6.0,0.0)):
    for ds,kw in (('正面全速',dict()),('斜 45°',dict(ang=math.pi/4)),('正面＋自轉',dict(yawrate=0.6)),('底盤慢 0.2 s 且多一拍延遲',dict(tau_b=0.20,lag=2)),('雷射雜訊 3 cm',dict(noise=0.03)),('0.15 m 前突然出現',dict(pop=0.15)),('0.10 m 前突然出現',dict(pop=0.10))):
        q=[go(a,d,0.26,seed=k,**kw) for k in range(6)]; print(nm.ljust(16),ds.ljust(22),'全程最近 %.3f m  最後停在 %.3f m'%(min(z[0] for z in q),np.mean([z[1] for z in q])))
