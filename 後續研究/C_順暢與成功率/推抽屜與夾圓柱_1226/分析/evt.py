# key supervisor events for early observation / push plan, several trips, one line each
import json,sys
R='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for t in sys.argv[1:]:
    ev=json.load(open(R+t+'.json')).get('events',[]); w=json.load(open(R+t+'_d2w.json'))['events']
    o={}
    for e in ev:
        if e['what'] in('dr_marker_early','dr_marker_early_used','dr_marker_early_redo','dr_push_plan','dr_push_none','dr_marker_goal'): o[e['what']]={k:v for k,v in e.items() if k in('t','shift_mm','dyaw_deg','waited_s','d_mm','ms','why')}
    ob=[e for e in w if e['what']=='pick_dr_observing'][-1]['t']; m=[e for e in w if e['what']=='pick_phase' and e.get('task')=='marker' and e['phase']=='APPROACH'][-1]['t']
    print(t,'arrived→pen approach %.2f s'%(m-ob),json.dumps(o))
