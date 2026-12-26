# clr.py TAG [step]: clearances along the real push motion (env/base/self + who), quick simulation
import sys,json,math,os
sys.path[:0]=['/tmp/claude-1000/s/234175212920/scratchpad/push/new','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, drawer_scene as DS, drawer_reach as DR_, drawer_push as DP, door_pick_ctrl as PK, cyl_reach_map as M, door_clear_door_fast as CF
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
tag=sys.argv[1]; st=float(sys.argv[2]) if len(sys.argv)>2 else 0.4
w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; ev=w['events']
po=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='PUSH_OVER'][0]; pl=[e for e in ev if e['what']=='pick_app' and e['app'].get('kind')=='dr_push'][-1]['app']['plan']
pv=[e for e in ev if e['what']=='pick_dr_pose_vision'][-1]['pose']; DS.set_pose(*pv)
t0=po['t']; i=int(np.argmin(abs(Z[:,0]-t0))); pp=DP.PushPath(PK.K.fk(Z[i,1:10],'link_tcp'),Z[i,1:4],pl); qo=pp.q_open0
end=[e['t'] for e in ev if e['what'] in ('pick_stop','pick_dr_closed') and e['t']>t0][0]
for t in np.arange(t0,end+1e-6,st):
    i=int(np.argmin(abs(Z[:,0]-t))); q=Z[i,1:10]; T=PK.K.fk(q,'link_tcp')
    if t-t0>=pp.To: qo=min(qo,pp.open_est(pp.pxz(T)[0]))
    DS.set_open(qo); c=CF.clear_door_fast(np.r_[q,math.radians(85.0)],M._T_WH0)
    print('%5.2f open %.3f env %.1f base %.1f self %.1f mm'%(t-t0,qo,c['env']*1e3,c['base']*1e3,c['self']*1e3),{k:str(v)[:60] for k,v in (c.get('who') or {}).items() if k in('env','self')},'q',np.round(q[3:],2).tolist())
print('plan',{k:pl[k] for k in('env','self','base','lim','side','dyaw','qd')})
