# 檢查：沒被推開 ⇒ 新舊完全一樣；被推開 4.3 cm ⇒ 舊的折回去、新的不折
import os, sys, math, importlib.util, numpy as np
os.environ['PICK_REF_LAG']='0.05'
def ld(f,n):
    sp=importlib.util.spec_from_file_location(n,f); m=importlib.util.module_from_spec(sp); sp.loader.exec_module(m); return m
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/b_weight','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']; os.chdir('/home/howardchen/masterthesis/evaluation')
A=ld('/home/howardchen/masterthesis/evaluation/door_pick_ctrl.py','ctl_old'); B=ld(os.environ['V'],'ctl_new'); T=A.XO.from_xytheta
b0=[0.866,2.983,0.785]; g=np.random.default_rng(1); mx=0
for _ in range(400):                                                  # 隨機彎的路，沒推開
    h=g.uniform(-3,3); k=g.uniform(-2,2); p=np.array(b0[:2])+g.uniform(-0.3,0.3,2); X=[]
    for i in range(21): X.append(T(float(p[0]),float(p[1]),0.3)); h+=k*0.013; p=p+0.013*np.array([math.cos(h),math.sin(h)])
    a=A.flow_pull(list(X),b0); c=B.flow_pull(list(X),b0,Xt=list(X)); d=B.flow_pull(list(X),b0); mx=max(mx,max(np.abs(np.array(a[0])-np.array(c[0])).max(),np.abs(np.array(a[0])-np.array(d[0])).max(),abs(a[1]-c[1])))
print('沒推開：新舊最大差',mx)
X=[T(0.866-0.02,3.02+0.0135*i,0.8) for i in range(21)]; Xr=list(X)
for i in range(21):
    p=X[i][:2,2]
    if np.hypot(*(p-np.array(b0[:2])))>=0.30: Y=np.array(X[i]); Y[0,2]-=0.043; X[i]=Y
for nm,r in (('舊',A.flow_pull(list(X),b0)),('新',B.flow_pull(list(X),b0,Xt=Xr))):
    P=np.array([[x[0,2],x[1,2]] for x in r[0]]); print(nm,'最大拉移 %.3f；沿路線每步前進最小 %.3f m（負＝折回）'%(r[1],np.diff(P[:,1]).min()),np.round(P[-10:,1],3).tolist())
