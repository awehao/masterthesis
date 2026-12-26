# why the other camera direction is not chosen: feasibility of each direction over the base candidates
import sys,json,math,time,os
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, drawer_scene as DS, drawer_reach as R, cyl_reach_map as M
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'; tag=sys.argv[1]; H=[float(x) for x in sys.argv[2:]] or [0.20]
w=json.load(open(D+tag+'_d2w.json')); Z=np.load(D+tag+'_stub.npz')['rows']; ev=w['events']; row=lambda t: Z[int(np.argmin(abs(Z[:,0]-t))),1:10]
DS.set_pose(*[e for e in ev if e['what']=='pick_dr_pose_vision'][-1]['pose']); tr=[e for e in ev if e['what']=='pick_dr_released'][-1]['t']; b0,q2=row(tr)[:3],row(tr)[3:]
c=R.exposed_center(0.2); zb=float(DS.SPEC['interior']['bottom_top_z'])
B=[b for b in R._frame_bases(c,np.arange(0.30,0.56,0.05),np.arange(-0.20,0.201,0.10),(0.0,)) if M.base_free(b)]
for h in H:
    R.OBS_H=h
    for of in (False,True):
        Ro=R.obs_R(of); To=R.obs_T(c,zb,Ro); rows=[]; why=dict(ik=0,clr=0)
        for b in B:
            qb=R.ik_branch(To,b)
            if qb is None: why['ik']+=1; continue
            ok,cc=R._clear(b,qb[0],0.2)
            rows.append((float(cc['env']),float(np.hypot(*(b[:2]-b0[:2]))),float(abs(qb[0]-q2).max()),(cc.get('who') or {}).get('env'),np.round(qb[0]-q2,2).tolist()))
        rows.sort(key=lambda r:-r[0]); print(tag,'H',h,'dir',of,'bases',len(B),'no ik',why['ik'],'env>=30mm',sum(r[0]>=0.03 for r in rows)); [print('    env %.1f mm dist %.2f max dq %.2f %s %s'%(r[0]*1e3,r[1],r[2],r[3],r[4])) for r in rows[:3]]
