import json, sys, numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
for t in sys.argv[1:]:
    j=json.load(open(D+t+'_d2w.json')); ev=j['events']; ce=j['ctrl_events'] or []; z=np.load(D+t+'_stub.npz'); L=z[z.files[0]]
    c=[e['t'] for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE'][0]; ls=[e['t'] for e in ev if e['what']=='pick_line_start'][0]
    ps=[e for e in ce+ev if e['what']=='pick_pass_slow'][:1]
    b0=[e['app'].get('base_goal') for e in ev if e['what']=='pick_app' and e['t']<c][-1]
    k=int(np.where((L[1:,16]<.0085)&(L[:-1,16]>=.0085)&(L[1:,0]>c-1.5))[0][0])+1
    u=L[k,1:3]-L[k-60,1:3]; u/=np.hypot(*u); o=[]
    for d in range(-300,101,40):
        i=k+d; s=100*float((L[i,1:3]-np.array(b0[:2]))@u); v=100*np.hypot(*(L[i,1:3]-L[i-10,1:3]))/(L[i,0]-L[i-10,0]); o.append('%+.1fs %5.1fcm %4.1f'%(L[i,0]-L[k,0],s,v))
    print(t,'slide→close %.2f'%(c-ls),'slow at',[(round(e['t']-c,2),{a:b for a,b in e.items() if a not in('what','t')}) for e in ps]); print('   ',' | '.join(o))
