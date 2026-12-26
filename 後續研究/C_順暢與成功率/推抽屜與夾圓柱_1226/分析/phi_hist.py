import json,sys,numpy as np,math
for r in sys.argv[1:]:
    D='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/'%r
    ev=json.load(open(D+'d2_d2w.json'))['events']; R=np.load(D+'d2_d2w.npz',allow_pickle=True)['rows']; t=R[:,0]; ph=np.degrees(R[:,10])
    t1=[e['t'] for e in ev if e['what']=='pick_dr_closed'][0]; st=[e['t'] for e in ev if e['what']=='pick_door_close_start'][0]
    out=[]; last=None
    for i in range(0,len(t),20):
        if t[i]<t1: continue
        if last is None or abs(ph[i]-last)>0.25: out.append('%.1f:%.1f(車%.2f,%.2f)'%(t[i]-st,ph[i],R[i,1],R[i,2])); last=ph[i]
        if t[i]>st+16: break
    print(r,' '.join(out[:40]))
