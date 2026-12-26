import json,sys,numpy as np,math
sys.path[:0]=['/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
from door_wbopt import K
for r in sys.argv[1:]:
    D='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/'%r
    ev=json.load(open(D+'d2_d2w.json'))['events']; R=np.load(D+'d2_d2w.npz',allow_pickle=True)['rows']; t=R[:,0]
    st=[e for e in ev if e['what']=='pick_door_close_start'][0]; cl=[e for e in ev if e.get('phase')=='CLOSE' and e['t']>st['t']][0]
    i=min(int(np.searchsorted(t,cl['t'])),len(t)-1); T=K.fk(R[i,1:10],'link_tcp')
    # 真實車位（Isaac truth）
    z=np.load(D+'log.npz',allow_pickle=True); keys=list(z.keys())[:20]
    cols=json.load(open(D+'result.json')).get('cols') if False else None
    print(r,'門角(rows10)',round(math.degrees(R[i,10]),2),'目標',st['T_grasp'],'phi_c',st['phi_c_deg'],'手',np.round(T[:3,3],4),'車',np.round(R[i,1:4],4),keys)
