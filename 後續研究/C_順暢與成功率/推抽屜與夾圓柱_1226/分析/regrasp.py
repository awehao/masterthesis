import json,sys
r=sys.argv[1]; D='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/'%r
ev=json.load(open(D+'d2_d2w.json'))['events']
t1=[e['t'] for e in ev if e['what']=='pick_binned']; t1=t1[-1] if t1 else 0
for e in ev:
    if e['t']>=t1-0.1 and e['what'] in('pick_phase','pick_stop','pick_dr_regrasp_hold','pick_dr_regrasp_vis','pick_dr_regrasp_vis_late','pick_dr_regrasp_deep','pick_dr_regrasp_retry','pick_base_arrived','pick_line_start','pick_dr_closed','pick_dr_vis_ignored','pick_binned'):
        print('%.2f %s'%(e['t'],e['what']),{k:v for k,v in e.items() if k not in('t','what','ctrl_t','n')})
        if e['what']=='pick_stop': break
