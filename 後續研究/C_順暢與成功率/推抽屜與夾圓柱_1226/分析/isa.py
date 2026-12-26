# Isaac run: drawer part events + push tracking + contact + drawer end state.  isa.py RUN
import json,sys,os
sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/motm_dry']
import numpy as np
r=sys.argv[1]; d='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/'%r
R=json.load(open(d+'result.json')); w=json.load(open(d+'d2_d2w.json')); ev=w['events']; dr=R['drawer']; mk=R['marker']
print('drawer keys',[k for k in dr if k not in('asset','readback','pose','pull')][:30])
print('drawer end',{k:dr[k] for k in dr if k.startswith(('q_','open','bound','end','final'))}); print('contact_max',R['contact_max'],'| run events',[ (e.get('t'),e.get('what') or e.get('ev')) for e in R['events'] if any(s in str(e) for s in('drawer','push','contact','abort'))][:14])
P=[e for e in ev if e['what']=='pick_phase' and e.get('phase') in('PUSH_OVER','PUSH')]; t0=P[0]['t'] if P else None
for e in ev:
    if t0 and t0-20<e['t']<t0+22 and e['what'].startswith('pick'): print('%7.2f %-22s %s'%(e['t'],e['what'],json.dumps({k:v for k,v in e.items() if k not in('t','what','n')},ensure_ascii=False)[:230]))
z=np.load(d+'log.npz',allow_pickle=True); L=z['L']; c=[str(x) for x in z['cols']]; cn=L[:,c.index('contact_n')]; t=L[:,0]
if t0: m=(t>t0)&(t<t0+12); print('contact during push max %.2f N at t0+%.2f'%(np.nanmax(cn[m]),t[m][int(np.nanargmax(cn[m]))]-t0))
log=np.array([x for x in (dr.get('log') or [])],float) if dr.get('log') else None
if log is not None and t0:
    print('drawer log cols',dr.get('log_cols')); m=(log[:,0]>t0-1)&(log[:,0]<t0+14); [print('   ',np.round(x,4).tolist()) for x in log[m][::max(1,int(m.sum()/18))]]; print('    last',np.round(log[-1],4).tolist())
