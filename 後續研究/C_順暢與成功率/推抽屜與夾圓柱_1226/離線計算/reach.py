"""夾著筆推抽屜：TCP 朝下、夾爪外殼側面頂橫桿。底盤離 TCP 多遠做得到（IK＋淨空）。p＝沿拉出方向離櫃心（m）。"""
import sys, os, math, numpy as np, time
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
import drawer_reach as R
import drawer_scene as D
import cyl_reach_map as M
import door_fast_kin as DFK
import door_wbopt as W
W.FINGER_Q=0.0019
SH=0.036; BAR=0.223      # 夾爪外殼半寬；橫桿外緣（關閉時，離櫃心）
o=np.array([float(D.POSE[0]),float(D.POSE[1])]); pu=D.PULL[:2]; n=np.array([-pu[1],pu[0]])
yf=R._yaw_face(); print('拉出方向',pu,'面向櫃',round(math.degrees(yf),1),'THR',W.THR)
def tcp(p,x,z,flip,yaw=0.0):
    c=np.r_[o+p*pu+x*n,z]; T=D.marker_T(c,yf+math.pi/2+yaw,flip); return T
def feas(p,z,d,la=0.0,x=0.0,qo=None,dy=0.0,flip=False):
    b=np.r_[o+(p+d)*pu+la*n, yf+dy]; T=tcp(p,x,z,flip)
    qo=min(0.2,max(0.0,p-SH-BAR)) if qo is None else qo
    g=R._ik_ok(lambda f:T,b,qo,flips=(False,)); return g
t0=time.time()
for z,p,lab in((0.46,0.489,'推的起點'),(0.46,0.36,'推到一半'),(0.46,0.256,'推的終點'),(0.66,0.36,'越過面板'),(0.70,0.36,'越過面板 0.70')):
    for fl in(False,True):
        s=[]
        for d in np.arange(0.22,0.70,0.04):
            g=feas(p,z,d,flip=fl); s.append('%.2f:%s'%(d,'--' if g is None else '%.0f/%.2f'%(1e3*g['env'],g['sigma'])))
        print(lab,'z',z,'p',p,'翻' if fl else '正',' '.join(s))
print('%.1f s'%(time.time()-t0))
