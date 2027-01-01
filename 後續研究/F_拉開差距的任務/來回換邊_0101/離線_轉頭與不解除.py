import sys,os,json,numpy as np
sys.path[:0]=['/tmp/claude-1000/s/088362368120/scratchpad/yt','/home/howardchen/masterthesis/evaluation/avoid_bench','/home/howardchen/masterthesis/evaluation']
import yield_topo as YT, lockstep as LS
B='topo@BACK=0.2,PAD=0.12:np-hr30-wz50-sha60-shz0-sp-ppT120F30-psm40-pst-psa50'
K=sorted((r['name'],r['seed']) for r in map(json.loads,open('/home/howardchen/masterthesis/後續研究/F_拉開差距的任務/來回換邊_0101/data/篩選.jsonl')) if r['req']==B and r['hit_dyn']>0)
i0,n=int(sys.argv[1]),2
for nm,sd in K[i0::n]:
    if os.fork()==0:
        k,kw=LS.parse(B); o,H,S,tap=LS.run('hard',nm,sd,k,trace=True,**kw); t=H[:,0]; mv=S['mov']; P=np.array([[m[3](a)[0] for m in mv] for a in t]); D=np.hypot(P[:,:,0]-H[:,1,None],P[:,:,1]-H[:,2,None]); i=int(np.argmax(D.min(1)<.55)); w=D[i].argmin(); T=t[i]
        f=mv[w][3]; g=np.arange(T-40,T,.05); V=np.array([f(a)[1] for a in g]); e=np.where((np.hypot(*V.T)[:-1]<.05)&(np.hypot(*V.T)[1:]>=.05)|((V[1:]*V[:-1]).sum(1)<0))[0]
        if len(e): a=T-g[e[-1]]; j=np.argmin(abs(t-(T-a))); d=D[j,w] if t[0]<=T-a else np.nan
        else: a,d=99,np.nan
        r=''
        if nm=='start':
            k,kw=LS.parse(B.replace('PAD=0.12','PAD=0.12,REL_PASS=5')); q=LS.run('hard',nm,sd,k,**kw); r='｜不解除：碰到 %d 最近 %.2f T %.1f'%(q['hit_dyn'],q['clr_dyn'],q['T'])
        print(nm,sd,'碰到時 %.1f s，行人上次轉頭在 %.1f 秒前，那時離車 %.1f m'%(T,a,d),r,flush=True); os._exit(0)
    os.wait()
