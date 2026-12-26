import sys,os,math,importlib.util,numpy as np
E='/home/howardchen/masterthesis/evaluation'; sys.path[:0]=[E+'/motm_b',E,E+'/b_weight']
sp=importlib.util.spec_from_file_location('crn','/tmp/claude-1000/s/234175212920/scratchpad/lead/cyl_reach_map.py'); N=importlib.util.module_from_spec(sp); sp.loader.exec_module(N)
b=np.array([-1.14,4.0914,2.3562]); rng=np.random.default_rng(1); s1=0.10*N.MOTM_T_WIN; ss=np.round(np.arange(N.MOTM_S0,s1+1e-9,N.MOTM_DS),4); n=int(sys.argv[1]); C={False:[0,0],True:[0,0]}; first=0
for k in range(n):
    c=np.array([-1.7713,4.2414])+(0 if k==0 else rng.normal(0,0.008,2)); a=c-b[:2]; a/=np.linalg.norm(a); o={}
    for fl in (False,True):
        Tg=N.grasp_T(c,a,fl); g=N.ik(Tg,b)
        if g is None: o[fl]='無解'; continue
        Tp=Tg.copy(); Tp[:3,3]-=N.PRE*np.r_[a,0.0]; gp=N.ik(Tp,b); cg=N.clear_ok(b,g[0]); cp=None if gp is None else N.clear_ok(b,gp[0])
        ok=[]
        for e in (np.array([0.,1.]),np.array([0.,-1.])):
            f=N._path_ik(Tg,b,e,[x for x in ss if x>=0],g[0]); w=N._path_ik(Tg,b,e,[x for x in ss[::-1] if x<=0],g[0]); ok.append(None if f is None or w is None else round(1e3*min(f[1],w[1])))
        fe=cp is not None and cp[0] and any(x is not None for x in ok); C[fl][0]+=fe; C[fl][1]+=1
        o[fl]=(round(g[0][0],2),'σ %.4f'%g[2],'抓 %.0f mm %s'%(1e3*cg[1]['env'],cg[0]),'預抓 %s'%(None if cp is None else '%.0f mm %s q1 %.2f'%(1e3*cp[1]['env'],cp[0],gp[0][0])),'沿路 %s'%ok)
    if k<6: print(c.round(4)); print('   正放',o[False]); print('   翻面',o[True])
print('正放可行 %d/%d，翻面可行 %d/%d'%(C[False][0],n,C[True][0],n))
