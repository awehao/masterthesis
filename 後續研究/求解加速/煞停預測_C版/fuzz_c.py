# 停止模擬 C 版對 Python 版：把真的狀態亂改（進度率、候選命令、設定點偏置、底盤保持、管線、命令上限），讓各種失敗與停法都出現，逐筆比
import pickle, sys, os, numpy as np
S='/tmp/claude-1000/s/234175212920/scratchpad/cs/'; sys.path[:0]=[S,'/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/b_weight','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']; os.chdir('/home/howardchen/masterthesis/evaluation')
import door_cstop as M, door_cstop_c as DC
DC.SRC=S+'cstop_c.c'; N=int(sys.argv[1]); rg=np.random.default_rng(int(sys.argv[2])); L=[]; P0=None
for f in sys.argv[3:]:
    fh=open(f,'rb')
    while True:
        try: r=pickle.load(fh)
        except (EOFError,pickle.UnpicklingError): break
        if r[0]=='init': P0=r[1]
        else: L.append((P0,r[1]))
bad=[]; why={}; mx=0.0; mo=0.0; objs={}
for k in range(N):
    P,st=L[rg.integers(len(L))]; P={k_:(np.array(v_) if isinstance(v_,np.ndarray) else v_) for k_,v_ in P.items()}; P.update({k_:np.array(P[k_],float) for k_ in ('lim_lo','lim_hi','q_lo','q_hi')}); st=dict(st); m=rg.integers(9); M.ACC_BLEND=bool(rg.random()<0.4); P=dict(P)
    if m==1: st['g']=float(st['g'])*rg.uniform(1,4)
    if m==2: st['pr_delta']=rg.normal(0,0.02,6)
    if m==3: st['u_prev']=np.asarray(st['u_prev'],float)+rg.normal(0,0.15,9)*np.r_[[0.3]*3,[1]*6]
    if m==4: st['g']=0.0; st['u_prev']=np.zeros(9); st['pipe']=[np.zeros(9) for _ in st['pipe']]; st['q']=np.asarray(st['q'],float)+np.r_[rg.normal(0,0.004,2),rg.normal(0,0.004),np.zeros(6)]; st.pop('u_first',None); st['hold']=0
    if m==5: st['base_hold']=np.asarray(st['q'],float)[:3]+rg.normal(0,0.003,3); st['g']=0.0
    if m==6: st['seed']=np.asarray(st['seed'],float)+rg.normal(0,0.25,6)
    if m==7: st['q']=np.asarray(st['q'],float)+np.r_[rg.normal(0,0.02,3),rg.normal(0,0.01,6)]
    if m==8: P['fric_ff']=float(rg.uniform(0.5,3)); st['g']=float(st['g'])*rg.uniform(0.2,1.5)
    if rg.random()<0.25: st['hold']=0
    if int(st.get('hold',0))>0 and rg.random()<0.3: st['u_first']=np.asarray(st['u_first'],float)*rg.uniform(0.2,1.8)
    st['rec']=bool(rg.random()<0.5); cs=M.CStop(P); cs.set_ref(st['Xd']); c=DC.CSim(cs,M); mt=int(rg.choice([80,80,80,12]))
    if rg.random()<0.15: i=rg.integers(6); cs.q_hi[i]=float(np.asarray(st['q'],float)[3+i])+0.001; c=DC.CSim(cs,M)
    if rg.random()<0.10: i=rg.integers(6); cs.lim_lo[i]=float(np.asarray(st['s'],float)[i])-0.001; c=DC.CSim(cs,M)
    a=cs.sim(st,max_ticks=mt); acl,atr=list(cs._cl),list(cs._tr); b=c.sim(st,max_ticks=mt); w=str(a['why']).split('|')[0]; why[w]=why.get(w,0)+1
    if a['ok']!=b['ok'] or str(a['why'])!=str(b['why']) or a['n_ticks']!=b['n_ticks'] or a['X'].shape!=b['X'].shape or (a.get('out') is None)!=(b.get('out') is None) or len(atr)!=len(cs._tr): bad.append((int(m),a['ok'],a['why'],a['n_ticks'],b['ok'],b['why'],b['n_ticks'])); continue
    mx=max(mx,float(np.abs(a['X']-b['X']).max()),float(np.abs(np.array(acl)-cs._cl).max()))
    if a.get('out'): mo=max(mo,max(float(max(np.abs(x[0]-y[0]).max(),np.abs(x[1]-y[1]).max())) for x,y in zip(a['out'],b['out'])),float(np.abs(np.array(a['props'])-np.array(b['props'])).max()))
print(N,'筆，不一致',len(bad)); [print('  ',str(x)[:330]) for x in bad[:6]]; print('最大差 X %.2g、逐步輸出 %.2g'%(mx,mo)); print('結果分布',why)
