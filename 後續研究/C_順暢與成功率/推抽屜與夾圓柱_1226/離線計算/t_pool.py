# per-sample drawer opening: pool result == serial result; and old vs new look-ahead clearance at the ticks where the hand was held (pg_A12r)
import sys,json,math,time
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, drawer_scene as DS, drawer_reach, drawer_push as DP, door_pick_ctrl as PK, door_drawer_ctrl as DC, door_pass_ctrl as P, cyl_reach_map as M, door_clear_door_fast as CF, door_wbopt as W, door_sweep_pool as SP
print('files', PK.__file__.split('/')[-2:], DC.__file__.split('/')[-1], P.__file__.split('/')[-1], SP.__file__.split('/')[-1])
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'; tag='pg_A12r'
w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; ev=w['events']
po=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='PUSH_OVER'][0]; pl=[e for e in ev if e['what']=='pick_app' and e['app'].get('kind')=='dr_push'][-1]['app']['plan']
DS.set_pose(*[e for e in ev if e['what']=='pick_dr_pose_vision'][-1]['pose'])
t0=po['t']; i=int(np.argmin(abs(Z[:,0]-t0))); pp=DP.PushPath(PK.K.fk(Z[i,1:10],'link_tcp'),Z[i,1:4],pl)
cls=[c for c in vars(DC).values() if isinstance(c,type) and '_advance_push' in vars(c)][0]
o=object.__new__(cls); o.task='marker'; o.phase='PUSH'; o.phi_now=math.radians(85.0); o.pp=pp; o.T_WH0=M._T_WH0
pool=SP.SweepPool(4); ms=[]
for t in np.arange(t0+pp.To+0.3,t0+pp.To+3.2,0.3):
    i=int(np.argmin(abs(Z[:,0]-t))); q=Z[i,1:10]; o.q_open=min(pp.q_open0,pp.open_est(pp.pxz(PK.K.fk(q,'link_tcp'))[0])); DS.set_open(o.q_open)
    Qs=[Z[min(i+int(round(k*0.03/np.median(np.diff(Z[:,0])))),len(Z)-1),1:10] for k in range(14)]     # the next 0.4 s of the recorded motion
    X=o._sweep_X(Qs); a=time.perf_counter(); h=pool.submit(o.T_WH0,W.FINGER_Q,W.PHI0,X,state=dict(bin=False,drawer=dict(q_open=o.q_open,pose=tuple(DS.POSE)))); r,why,_=pool.collect(h,1.0); ms.append((time.perf_counter()-a)*1e3)
    s_new=[];
    for x in X: DS.set_open(x[10]); s_new.append(CF.clear_door_fast(x,o.T_WH0)['env'])
    DS.set_open(o.q_open); s_old=[CF.clear_door_fast(x[:10],o.T_WH0)['env'] for x in X]
    print('%.2f open %.3f..%.3f  old look-ahead %.1f mm  new %.1f mm  pool=serial %s'%(t-t0-pp.To,X[0,10],X[-1,10],min(s_old)*1e3,min(s_new)*1e3,np.array_equal([c['env'] for c in r],s_new)))
print('pool ms',np.round(ms,1).tolist())
