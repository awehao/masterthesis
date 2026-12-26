# viewing pose used in runs: tool yaw relative to the pull direction, joints before/after
import json,os,sys,math
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np, door_pick_ctrl as PK
R='/home/howardchen/masterthesis/evaluation/'
for t in sys.argv[1:]:
    f=R+('runs/m8house_d2_unified_%s/d2_d2w.json'%t if t.isdigit() else 'results/motm_direct/d2/'+t+'_d2w.json')
    ev=json.load(open(f)).get('events') or []
    a=[e for e in ev if e.get('what')=='pick_app' and e['app'].get('kind')=='observe']; s=[e for e in ev if e['what']=='pick_dr_start']
    if not a or not s: print(t,'no'); continue
    q=np.array(a[-1]['app']['q_obs']); b=np.array(a[-1]['app']['base_goal']); pu=np.array(s[-1]['pull']); T=PK.K.fk(np.r_[b,q],'link_tcp')
    ang=lambda v:round((math.degrees(math.atan2(v[1],v[0])-math.atan2(pu[1],pu[0]))+180)%360-180,1)
    o=[e for e in ev if e['what']=='pick_phase' and e.get('task')=='observe'][-1]; e2=[e for e in ev if e['what']=='pick_dr_observing'][-1]
    print(t,'tool x vs pull',ang(T[:2,0]),'tool y vs pull',ang(T[:2,1]),'q_obs',np.round(q,2).tolist(),'took %.2f'%(e2['t']-o['t']))
