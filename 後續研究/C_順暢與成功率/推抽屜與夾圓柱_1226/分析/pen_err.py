# pen_err.py TAG...: hand vs pen (drawer frame) while closing on the pen; quick simulation
import sys,json,math,os
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
import cyl_reach_map as M
def fk(q):
    import door_pick_ctrl as PK
    return PK.K.fk(q,'link_tcp')
for tag in sys.argv[1:]:
    w=json.load(open(D+tag+'_d2w.json')); st=json.load(open(D+tag+'_stub.json')); Z=np.load(D+tag+'_stub.npz')['rows']
    ev=w['events']; ap=[e for e in ev if e['what']=='pick_phase' and e.get('task')=='marker' and e.get('phase')=='APPROACH']
    if not ap: print(tag,'no marker'); continue
    t0=ap[0]['t']; ph=[(e['t'],e.get('phase'),{k:v for k,v in e.items() if k in('ep_mm','er_deg','err_mm','aim_mm')}) for e in ev if e['what']=='pick_phase' and t0<=e['t']<t0+12]
    print('==',tag,[(round(a-t0,2),b,c) for a,b,c in ph][:8])
    pen=np.array(st['drawer']['marker_end']) if not st['drawer']['marker_attached'] and len([x for x in ph if x[1]=='LIFT'])==0 else None
    g=[e for e in ev if e['what']=='pick_app' and e['app'].get('kind')=='marker'][0]['grasp_xyz']
    tc=[a for a,b,c in ph if b=='CLOSE']
    for t in ([tc[0]-1.5,tc[0]-1,tc[0]-.5,tc[0]-.2,tc[0],tc[0]+.2,tc[0]+.4,tc[0]+.8,tc[0]+1.5] if tc else []):
        i=int(np.argmin(abs(Z[:,0]-t))); q=Z[i,1:10]; T=fk(q); print('  t%+.1f'%(t-tc[0]),'tcp-goal mm',np.round((T[:3,3]-np.array(g))*1e3,1),'' if pen is None else 'tcp-pen mm %s'%np.round((T[:3,3]-pen)*1e3,1),'base',np.round(q[:3],4),'tool z',np.round(T[2,2],3))
