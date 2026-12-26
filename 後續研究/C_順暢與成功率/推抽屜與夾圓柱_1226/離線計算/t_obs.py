# offline: viewing pose with the shortest joint travel, both layouts, then the pen grasp and the push plan from it
import sys,json,math,time,os
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, drawer_scene as DS, drawer_reach as R, drawer_push as DP, door_pick_ctrl as PK
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for tag in sys.argv[1:]:
    w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; ev=w['events']; row=lambda t: Z[int(np.argmin(abs(Z[:,0]-t))),1:10]
    DS.set_pose(*[e for e in ev if e['what']=='pick_dr_pose_vision'][-1]['pose'])
    tp=[e for e in ev if e['what']=='pick_dr_pulled'][-1]['t']; tr=[e for e in ev if e['what']=='pick_dr_released'][-1]['t']
    ob=[e for e in ev if e['what']=='pick_app' and e['app'].get('kind')=='observe'][-1]['app']; mk=[e for e in ev if e['what']=='pick_app' and e['app'].get('kind')=='marker'][-1]
    q1=row(tp-1.5)[3:]; q2=row(tr)[3:]; pen=np.array(mk['grasp_xyz']); st=pen
    for nm,qn in (('old',None),('near',q1)):
        t0=time.time(); o=R.select_observe(0.2,row(tp)[:3] if nm=='old' else np.array(row(tp)[:3]),False,qn); ms=(time.time()-t0)*1e3
        if o is None: print(tag,nm,'none'); continue
        dq=np.array(o['q_obs'])-q2; T=max(max(4.0,float(np.hypot(*(np.array(o['base'][:2])-row(tr)[:2])))/0.12+2.0),1.875*abs(dq).max()/1.0+1.0)
        c=np.array([float(st[0]),float(st[1]),0.4614]); m=R.select_marker(c,PK.math.atan2(DS.PULL[0],-DS.PULL[1]) if False else R._yaw_face()+math.pi/2,0.2,np.array(o['base']),1.0,0.02,np.array(o['T_obs'])[:3,:3],np.array(o['T_obs']))
        print(tag,nm,'base',np.round(o['base'],3).tolist(),'dq',np.round(dq,2).tolist(),'T %.2f'%T,'env %.3f sig %.3f'%(o['env'],o['sigma_min']),'ms %.0f'%ms,'| pen',None if m is None else ('base',np.round(m['base'],3).tolist(),'env %.3f'%m['env'],'flip',m['flip']))
        if m is not None:
            Tl=np.array(m['T_grasp'],float).copy(); Tl[2,3]+=0.05; p=DP.select_push(Tl,np.array(m['base'][:3]),o['q_obs'],0.2,(0.77,-0.97) if 'B' in tag else (-0.5,-1.0)); print('     push',None if p is None else {k:p[k] for k in('To','Tp','side','env','self','qd','flip')},DP.select_push.why if p is None else '')
