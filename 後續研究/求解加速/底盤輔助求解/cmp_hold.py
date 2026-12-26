# 存下來的慢的輔助求解：原本的 OSQP 與對偶作用集法各解一次，比時間與解差多少（用法 cmp_hold.py <h_*.npz …>）
import sys,time,numpy as np
sys.path.insert(0,'/home/howardchen/masterthesis/evaluation')
sys.path.insert(0,'/home/howardchen/masterthesis/src/ammr_wholebody_mpc'); import os; os.environ.setdefault('WB_FAST','1')
import gmpc_wb_ramp as G, osqp
from scipy import sparse
W=None
for f in sys.argv[1:]:
    z=np.load(f); P,q,A,l,u=sparse.csc_matrix(z['P']),z['q'],sparse.csc_matrix(z['A']),z['l'],z['u']
    t=time.perf_counter(); m=osqp.OSQP(); m.setup(P=P,q=q,A=A,l=l,u=u,verbose=False,eps_abs=1e-5,eps_rel=1e-5,polish=False,max_iter=8000); r=m.solve(); a=(time.perf_counter()-t)*1e3
    t=time.perf_counter(); x,y,i=G.qp_dual_active(P,q,A,l,u,max_steps=200); b=(time.perf_counter()-t)*1e3
    t=time.perf_counter(); x2,y2,i2=G.qp_dual_active(P,q,A,l,u,max_steps=200,warm=W); c=(time.perf_counter()-t)*1e3
    if x2 is not None and i2.get('act') is not None: W=(list(i2['act']),list(i2['sgn']))
    J=lambda v: float(.5*v@(P@v)+q@v); vi=lambda v: float(max((l-A@v).max(),(A@v-u).max(),0))
    print(A.shape,'OSQP %.1f ms %d 次 %s 違反 %.1e'%(a,r.info.iter,r.info.status,vi(r.x)),'｜對偶法 %.1f ms %s 步 違反 %s，沿用上次 %.1f ms %s 步；第一拍命令差 %s，目標值差 %s'%(b,i.get('steps'),i.get('why') if x is None else '%.0e'%vi(x),c,i2.get('steps'),None if x is None else np.abs(x[:3]-r.x[:3]).max().round(7),None if x is None else J(x)-J(r.x)))
