import json,sys,numpy as np,math
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for tag in sys.argv[1:]:
    w=json.load(open(D+tag+'_d2w.json')); ev=w['events']; R=np.load(D+tag+'_stub.npz')['rows']
    tc=[e['t'] for e in ev if e['what']=='pick_dr_closed'][0]; td=[e['t'] for e in ev if e['what']=='pick_door_close_start'][0]
    print('==',tag,'drawer closed',round(tc,1),'door start',round(td,1))
    for t in np.arange(tc,td+0.1,5.0):
        i=int(np.argmin(abs(R[:,0]-t))); j=int(np.argmin(abs(R[:,0]-min(t+5,td)))); L=np.hypot(np.diff(R[i:j+1:10,1]),np.diff(R[i:j+1:10,2])).sum()
        e_=[(e['what'],e.get('d') or e.get('why') or '') for e in ev if t<=e['t']<t+5 and e['what'] in('yield_topo','yield_topo_release','nav_hold','lenient_warning','yield_side','park','pick_binned','pick_stowed')]
        print('  +%4.1f pos %6.2f %6.2f yaw %5.0f v %.3f'%(t-tc,R[i,1],R[i,2],math.degrees(R[i,3])%360,L/max(R[j,0]-R[i,0],.01)),e_[:4])
