import sys,json,math
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, drawer_scene as DS, drawer_reach as R, drawer_push as DP, door_pick_ctrl as PK, door_clear_door_fast as CF, cyl_reach_map as M, door_fast_kin as DFK, door_wbopt as W
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'; tag=sys.argv[1]
w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; ev=w['events']; row=lambda t: Z[int(np.argmin(abs(Z[:,0]-t))),1:10]
DS.set_pose(*[e for e in ev if e['what']=='pick_dr_pose_vision'][-1]['pose']); l=[e for e in ev if e['what']=='pick_phase' and e['phase']=='LIFT'][-1]['t']; q=row(l); T=PK.K.fk(q,'link_tcp'); pl=[e for e in ev if e['what']=='pick_app' and e['app'].get('kind')=='dr_push'][-1]['app']['plan']
print('FINGER_Q',W.FINGER_Q,'tcp z',round(T[2,3],4))
P=DP.PushPath(T,q[:3],pl); prev=q[3:].copy()
for t in np.linspace(0,2.4,13):
    x,r,sm=DFK.ik_closure_fc(P.tcp(t),P.base(t),prev); DS.set_open(0.2); c=CF.clear_door_fast(np.r_[P.base(t),x,math.radians(85.0)],M._T_WH0); print('t %.1f z %.3f p %.3f env %.1f mm'%(t,P.tcp(t)[2,3],P.pxz(P.tcp(t))[0],c['env']*1e3),c['who']['env'],'res %.0e'%r); prev=x
