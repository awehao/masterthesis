import json,sys,numpy as np
for tag in sys.argv[1:]:
    p='evaluation/results/motm_direct/d2/'+tag; ev=json.load(open(p+'_d2w.json'))['events']; z=np.load(p+'_stub.npz',allow_pickle=True)['rows']
    a=next(e for e in ev if e.get('what')=='pick_start'); b=np.array(a['base_goal'][:2]); t=z[:,0].astype(float); print('==',tag,'t',round(a['t'],1),'goal',b.round(2))
    for T in np.arange(a['t'],a['t']+40,2.0):
        i=min(np.searchsorted(t,T),len(t)-1); q=z[i,1:3].astype(float); print('%.0f(%.2f,%.2f|%.2f)'%(T-a['t'],q[0],q[1],np.hypot(*(q-b))),end=' ')
    print()
    print([ (round(e['t'],1),e['what']) for e in ev if a['t']<=e.get('t',0)<=a['t']+60][:14])
