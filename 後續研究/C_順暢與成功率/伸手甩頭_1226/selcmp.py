# selcmp.py <A|B> <n noise> : chosen grasp with the installed selection (PICK_SEL_ENV off) and with the check of both gripper orientations, recorded cylinder estimates ± noise
import sys,os,json,math,time,importlib.util,numpy as np
E='/home/howardchen/masterthesis/evaluation'; sys.path[:0]=[E+'/motm_b',E,E+'/b_weight']
os.environ['PICK_SEL_ENV']='0.04'
sp=importlib.util.spec_from_file_location('crn','/tmp/claude-1000/s/234175212920/scratchpad/lead/cyl_reach_map.py'); N=importlib.util.module_from_spec(sp); sp.loader.exec_module(N)
Y,nn=sys.argv[1],int(sys.argv[2]); rng=np.random.default_rng(3)
R=[json.loads(l) for l in open('/home/howardchen/masterthesis/後續研究/C_順暢與成功率/isaac_1226_定案/isaac.jsonl') if l.strip()]
DR=np.array([float(x) for x in os.environ.get('B_DR_PRIOR','-3.5,10.3,3.1416').split(',')][:2]); seen=set(); bad=[0,0,0]; dt=[[],[]]
for r in R:
    if r.get('lay')!=Y or r['seed'] in seen or r['run']<622: continue
    D=E+'/runs/m8house_d2_unified_%d/'%r['run']
    try:
        ev=[json.loads(l[l.index('{'):]) for l in open(D+'sup.log',errors='ignore') if '"pick_estimate"' in l]; L=np.load(D+'log.npz')['L']
    except Exception as x: continue
    if not ev: continue
    e=ev[0]; b=L[min(int(np.searchsorted(L[:,0],e['t'])),len(L)-1),1:4]; seen.add(r['seed']); row=[]
    for k in range(nn):
        c=np.array(e['c_map'][:2])+(0 if k==0 else rng.normal(0,0.006,2)); o=[]
        for i,v in enumerate((0.0,0.04)):
            N.SEL_ENV=v; t0=time.time(); s=N.select_motm(c,b,0.10,goal_next=DR); dt[i].append(time.time()-t0); o.append(None if s is None else (round(1e3*s['env_min']),s['flip'],np.round(s['base'],2).tolist(),round(s['q'][0],1)))
        bad[0]+=1; bad[1]+=o[0] is not None and o[0][0]<40; bad[2]+=o[1] is not None and o[1][0]<40; row.append(o)
    df=[o for o in row if o[0]!=o[1]]; print(Y,r['seed'],'第 %d 趟'%r['run'],'現在',row[0][0],'｜不同的 %d/%d'%(len(df),nn),df[:1],flush=True)
print(Y,'共 %d 次：離桌面不到 40 mm 現在 %d 次、修正後 %d 次；計算 %.2f → %.2f s'%(bad[0],bad[1],bad[2],np.mean(dt[0]),np.mean(dt[1])))
