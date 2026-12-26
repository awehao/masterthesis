# 停止模擬 C 版對 Python 版：用真的開門紀錄的輸入逐筆比（X、停穩拍數、失敗原因、逐物理步輸出、閉鏈偏差）與時間
import pickle, sys, time, glob, os, numpy as np
S='/tmp/claude-1000/s/234175212920/scratchpad/cs/'; sys.path[:0]=[S,'/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/b_weight','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']; os.chdir('/home/howardchen/masterthesis/evaluation')
import door_cstop as M, door_cstop_c as DC
DC.SRC=S+'cstop_c.c'; tot={}; dm=dict(X=0.0,out=0.0,props=0.0,cl=0.0); bad=[]; tp=[]; tc=[]; tr=[]; why={}
for f in sys.argv[1:]:
    fh=open(f,'rb'); cs=c=None; n=0
    while True:
        try: r=pickle.load(fh)
        except (EOFError, pickle.UnpicklingError): break
        if r[0]=='init': cs=M.CStop(r[1]); c=DC.CSim(cs,M); continue
        _,st,_,_,_,ms=r; cs.set_ref(st['Xd']); t=time.perf_counter(); a=cs.sim(st); tp.append((time.perf_counter()-t)*1e3); acl,atr=list(cs._cl),list(cs._tr); t=time.perf_counter(); b=c.sim(st); tc.append((time.perf_counter()-t)*1e3); tr.append(ms); n+=1; k=str(a['why'])[:30]; why[k]=why.get(k,0)+1
        if a['ok']!=b['ok'] or a['why']!=b['why'] or a['n_ticks']!=b['n_ticks'] or a['X'].shape!=b['X'].shape: bad.append((n,a['ok'],a['why'],a['n_ticks'],b['ok'],b['why'],b['n_ticks'])); continue
        dm['X']=max(dm['X'],float(np.abs(a['X']-b['X']).max())); dm['cl']=max(dm['cl'],float(np.abs(np.array(acl)-cs._cl).max()))
        if (a.get('out') is None)!=(b.get('out') is None): bad.append((n,'out')); continue
        if a.get('out'): dm['out']=max(dm['out'],max(float(max(np.abs(x[0]-y[0]).max(),np.abs(x[1]-y[1]).max())) for x,y in zip(a['out'],b['out']))) if len(a['out'])==len(b['out']) else 9; dm['props']=max(dm['props'],float(np.abs(np.array(a['props'])-np.array(b['props'])).max()))
        if atr!=cs._tr: dm['tr']=dm.get('tr',0)+1
    print(os.path.basename(f),n,'筆')
print('不一致',len(bad),bad[:5]); print('最大差',{k:float('%.3g'%v) for k,v in dm.items()}); print('結果分布',why)
q=lambda v: '中位 %.2f、95%% %.2f、最大 %.2f ms'%(np.median(v),np.percentile(v,95),np.max(v)); print('Python（離線）',q(tp)); print('Python（實際跑的時候）',q(tr)); print('C',q(tc))
