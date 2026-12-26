# offline: unfolding to the pre-grasp pose instead of the grasp pose: solvable? joint travel, clearance along the way (car at the door station), both layouts' recorded starts
import sys,json,math
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, door_close_ctrl as DC, door_pick_ctrl as PK, door_clear_door_fast as CF, door_wbopt as W
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
cls=DC.DoorCloseCtrl
for tag in sys.argv[1:]:
    w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; ev=w['events']; row=lambda t: Z[int(np.argmin(abs(Z[:,0]-t))),1:10]
    st=[e for e in ev if e['what']=='pick_door_close_start'][-1]; ps=[e for e in ev if e['what']=='pick_start'][-1]; bi=[e for e in ev if e['what']=='pick_phase' and e['phase']=='BIND'][-1]['t']; ap=[e for e in ev if e['what']=='pick_phase' and e['phase']=='APPROACH'][-1]['t']
    qg=row(bi); q0=row(st['t']); o=object.__new__(cls); o.q_c=qg[3:].copy(); T=PK.K.fk(qg,'link_tcp'); o.T_grasp=T; o.d_line=0.08; o.log=[]; o._ev=lambda *a,**k: print('   ',a,k); o.phase='UNFOLD'; o.t=0.0
    try: qp=o._park_pre_q(np.r_[qg[:3],q0[3:]])
    except Exception as e: print(tag,'err',repr(e)[:200]); continue
    phi=math.radians(st['phi_c_deg'])
    for nm,qt in (('grasp',qg[3:]),('pre',qp)):
        if qt is None: print(tag,nm,'none'); continue

        dq=np.abs(qt-q0[3:]).max(); print(tag,nm,'max dq %.2f rad -> unfold %.2f s (0.6) / %.2f s (1.0)'%(dq,1.875*dq/0.6+0.5,1.875*dq/1.0+0.5),'joints',np.round(qt,2).tolist())
