# push plan starting from the grasp height: found? clearances? duration? (recorded pen poses of the quick trips)
import sys,json,math,time
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, drawer_scene as DS, drawer_reach as R, drawer_push as DP, door_pick_ctrl as PK, door_drawer_ctrl as DC, door_close_ctrl
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for tag in sys.argv[1:]:
    w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; ev=w['events']; row=lambda t: Z[int(np.argmin(abs(Z[:,0]-t))),1:10]
    DS.set_pose(*[e for e in ev if e['what']=='pick_dr_pose_vision'][-1]['pose']); l=[e for e in ev if e['what']=='pick_phase' and e['phase']=='LIFT'][-1]['t']; q=row(l); T=PK.K.fk(q,'link_tcp'); ob=[e for e in ev if e['what']=='pick_app' and e['app'].get('kind')=='observe'][-1]['app']['q_obs']
    for nl in (False,True):
        DP.NOLIFT=nl; Tl=T.copy(); Tl[2,3]+=DP.LIFT_M; t0=time.time(); p=DP.select_push(Tl,q[:3],ob,0.2,(0.77,-0.97) if '_B' in tag else (-0.5,-1.0)); print(tag,'no lift' if nl else 'lift   ',None if p is None else {k:p[k] for k in('To','Tp','side','env','self','qd')},DP.select_push.why if p is None else '','%.0f ms'%((time.time()-t0)*1e3))
