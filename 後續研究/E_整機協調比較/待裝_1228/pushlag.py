# 用錄下的趟重算「夾筆推抽屜」每個候選：車子照計畫、落後 0.3／0.6 s 時，手臂自身間距最小值
import sys,os,json,math,numpy as np
sys.path[:0]=['evaluation','evaluation/motm_b','src/ammr_wholebody_mpc']
import drawer_push as DP, cyl_reach_map as M, door_clear_door_fast as CF, door_fast_kin as DFK, door_drawer_ctrl as DC
D=DP.D; lo,hi=np.asarray(M.LIM.lower,float),np.asarray(M.LIM.upper,float)
def load(src):
    if src.isdigit():
        p='evaluation/runs/m8house_d2_unified_%s/'%src; w=json.load(open(p+'d2_d2w.json'))['events']; ev=json.load(open(p+'sup.json'))['events']; L=np.load(p+'log.npz')['L']
    else:
        p='evaluation/results/motm_direct/d2/%s'%src; w=json.load(open(p+'_d2w.json'))['events']; ev=json.load(open(p+'.json'))['events']; L=np.load(p+'_stub.npz')['rows']
    a=[e for e in w if e['what']=='pick_phase' and e.get('phase')=='PUSH_OVER'][0]; pl=[e for e in ev if e['what']=='dr_push_plan'][-1]['plan']; ex=[e for e in w if e['what']=='pass_start'][0]['base_end'][:2]
    qo=[e for e in w if 'q_open' in e]; k=np.searchsorted(L[:,0],a['t']); return L[k,1:10].astype(float),pl,np.asarray(ex,float),a
def run(q9,plan,lag):
    P=DP.PushPath(T0,b0,plan); T=P.To+P.Tp; prev=q9[3:].copy(); mn=dict(self=9.,env=9.,base=9.,lim=9.); at=None
    for t in np.linspace(0,T,37):
        b=P.base(max(t-lag,0.0)); q,r,sm=DFK.ik_closure_fc(P.tcp(t),b,prev); q=prev+((np.asarray(q,float)-prev+math.pi)%(2*math.pi)-math.pi)
        if r>1e-4 or sm<0.02: return dict(bad='ik',t=round(t,2))
        D.set_open(P.open_est(P.pxz(P.tcp(t))[0]) if t>P.To else P.q_open0); c=CF.clear_door_fast(np.r_[b,q,math.radians(85.0)],M._T_WH0)
        if c['self']<mn['self']: at=round(t,2)
        for k in ('self','env','base'): mn[k]=min(mn[k],float(c[k]))
        mn['lim']=min(mn['lim'],float(min((q-lo).min(),(hi-q).min()))); prev=q
    return {k:round(v,4) for k,v in mn.items()}|{'t':at}
for src in sys.argv[1:]:
    q9,pl,ex,a=load(src); b0=q9[:3]; T0=DC.P.K.fk(q9,'link_tcp'); o,pu,nn=DP.frame(); sg=float(np.sign((ex-b0[:2])@nn)); ye=(math.atan2(*(ex-b0[:2])[::-1])-b0[2]+math.pi)%(2*math.pi)-math.pi
    print('==',src,'實際用',{k:pl[k] for k in('side','back','dyaw','self','To','Tp','b2')})
    fl=DP.best_flip(T0[:3,:3])
    for back in (0.0,0.05):
        for la in (0.2,0.1,0.0):
            for dy in ((0.35,0.0) if abs(ye)>0.35 else (0.0,)):
                if la==0.0 and dy>0 and back>0: continue
                b2=np.r_[b0[:2]+back*pu+la*sg*nn,b0[2]+dy*float(np.sign(ye))]; plan=dict(flip=fl,q_open=0.2,b2=list(b2),To=pl['To'],Tp=pl['Tp'],x1=0.0)
                r=[run(q9,plan,g) for g in (0.0,0.3,0.6)]
                print('  退%.2f 側%.1f 轉%.2f'%(back,la,dy),'｜'.join(('self %.4f@%s env %.3f base %.2f lim %.2f'%(x['self'],x['t'],x['env'],x['base'],x['lim']) if 'self' in x else str(x)) for x in r))
