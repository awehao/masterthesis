"""離線檢查：控制器推抽屜的參考跟離線路徑一致；開關全關時程式流程不變（只看有沒有多出屬性）。"""
import sys, os, math, numpy as np
S='/tmp/claude-1000/s/234175212920/scratchpad/'
sys.path[:0]=[S+'push/new','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
import drawer_reach as R, drawer_scene as D, cyl_reach_map as M
import drawer_push as DP
D.set_pose(-4.8114,10.3335,math.radians(92.02)); D.set_open(0.2)
Tg=R.grasp_T(np.array((-4.5493,10.3493,0.4591)),math.radians(-88.19),True); Tl=Tg.copy(); Tl[2,3]+=0.05; b=np.array((-4.121,10.2643,-3.1063))
p=DP.select_push(Tl,b,None,0.2,(0.0,1.5)); P=DP.PushPath(Tl,b,p); print(p)
T=P.To+P.Tp
for t in np.linspace(0,T,14): 
    X=P.tcp(t); pxz=P.pxz(X); print('%.2f p %.3f x %+.3f z %.3f 開度 %.3f 底盤 %s 工具y %s'%(t,*pxz,P.open_est(pxz[0]) if t>P.To else P.q_open0,np.round(P.base(t),3),np.round(X[:3,1],2)))
v=np.array([np.linalg.norm(P.tcp(t+0.01)[:3,3]-P.tcp(t)[:3,3])/0.01 for t in np.linspace(0,T,200)]); print('手最快 %.2f m/s'%v.max())
