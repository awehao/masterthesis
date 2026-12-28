# 用錄下的趟：原挑法 vs 新挑法各選了什麼、花多久、用實際起點走一遍（車慢 0–0.9 秒、起點偏 ±1 cm）有沒有過
import sys,os,time,json,math,numpy as np
S='/tmp/claude-1000/s/088362368120/scratchpad'
sys.path[:0]=[S+'/pl','evaluation','evaluation/motm_b','src/ammr_wholebody_mpc',S]
import importlib; src=open(S+'/pushlag.py').read().split("for src in sys.argv[1:]:")[0].replace("sys.path[:0]=","_p="); exec(src)
import drawer_push as DP
assert 'scratchpad' in DP.__file__
def ev_goal(n):
    p='evaluation/runs/m8house_d2_unified_%s/sup.json'%n if n.isdigit() else 'evaluation/results/motm_direct/d2/%s.json'%n
    return np.asarray([e for e in json.load(open(p))['events'] if e['what']=='dr_marker_goal'][-1]['base'],float)
tot={0:[0,0],1:[0,0]}
for n in sys.argv[1:]:
    q9,pl,ex,a=load(n); T=DC.P.K.fk(q9,'link_tcp').copy(); bn=ev_goal(n); out=[]
    W=json.load(open(('evaluation/runs/m8house_d2_unified_%s/d2_d2w.json'%n) if n.isdigit() else 'evaluation/results/motm_direct/d2/%s_d2w.json'%n))['events']; pa=[e for e in W if e['what']=='pick_app']
    mk=[e for e in pa if e['app'].get('kind')=='marker'][-1]; ob=[e for e in pa if e['app'].get('kind')=='observe'][-1]; pp=[e for e in pa if e['app'].get('kind')=='dr_push'][-1]['app']['plan']
    E=json.load(open('evaluation/runs/m8house_d2_unified_%s/sup.json'%n if n.isdigit() else 'evaluation/results/motm_direct/d2/%s.json'%n))['events']
    ps=[e for e in E if e['what']=='dr_handle_vision'][-1]['pose']; D.set_pose(ps[0],ps[1],math.radians(ps[2]))
    T[:3,3]=mk['grasp_xyz']; T[2,3]+=DP.LIFT_M; bn=np.asarray(mk['app']['base_goal'],float); qo=float(pp['q_open']); q0_=np.asarray(ob['app']['q_obs'],float)
    yw=math.atan2(T[1,0],T[0,0]); T[:3,:3]=D.marker_T(np.zeros(3),0.0,False)[:3,:3] if False else T[:3,:3]
    for k,lg in enumerate(((),(0.5,1.0))):
        DP.LAGS=lg; t0=time.perf_counter(); r=DP.select_push(T,bn,q0_,qo,ex); ms=1e3*(time.perf_counter()-t0)
        if r is None: out.append(('無',DP.select_push.why)); continue
        g=globals(); g['b0']=q9[:3]; g['T0']=DC.P.K.fk(q9,'link_tcp'); res=[]
        for lag in (0.0,0.3,0.6,0.9,1.2):
            x=run(q9,r,lag); res.append('ik' if 'bad' in x else round(1e3*x['self'],1))
        ok=sum(isinstance(v,float) and v>=5.0 for v in res); tot[k][0]+=ok; tot[k][1]+=len(res)
        out.append((r['back'],r.get('side',None),round(r['b2'][2]-bn[2],2),'早到%s'%r.get('kb',1.0),'To+Tp %.1f'%(r['To']+r['Tp']),r['robust'],dict(DP.select_push.why) if k else '','%.0f ms'%ms,'self',res))
    rr=[]
    for lag in (0.0,0.3,0.6,0.9):
        x=run(q9,dict(pl,flip=pp['flip'],q_open=qo,x1=0.0),lag); rr.append('ik' if 'bad' in x else round(1e3*x['self'],1))
    same=(out[0][:4]==out[1][:4]); print('一樣' if same else '改選',n,'實際',(pl['back'],pl['side'],pl['dyaw']),round(pl['To']+pl['Tp'],1),rr,'｜原',*out[0],'｜新',*out[1],flush=True)
print(tot)
