import json,numpy as np,sys
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import door_wbopt as WB, door_clear_door_fast as F
r=sys.argv[1]; d=M+'evaluation/runs/m8house_d2_unified_%s/'%r; j=json.load(open(d+'d2_d2w.json')); z=np.load(d+'log.npz'); L=z['L']; c=[str(x) for x in z['cols']]; T=np.array(j['T_true']); ph=L[:,c.index('phi')]
ev=j['events']; pi=lambda t: ph[min(np.searchsorted(L[:,0],t),len(ph)-1)]; t0=[e['t'] for e in ev if e['what']=='pick_phase' and e.get('phase')=='RETURN' and pi(e['t'])>1.4][-1]; tb=[e['t'] for e in ev if e['what'] in ('door_bind2_committed',) ]; print(r,'RETURN',t0,'事件',sorted({e['what'] for e in ev if e['t']>t0})[:0]) if 0 else None
k=np.where((L[:,0]>t0)&(L[:,2]<0.3)&(ph>1.4))[0][::20]; o=[]
for i in k: o.append((L[i,0],F.clear_door_fast(np.r_[L[i,1:10],ph[i]],T)['base'],L[i,1],L[i,2],np.degrees(L[i,3])))
o=np.array(o); print(r,'門開著時、過門後最近 %.1f cm @ t%.1f (%.3f %.3f %.0f°)'%(100*o[:,1].min(),*o[o[:,1].argmin(),[0,2,3,4]])); print('   ',' '.join('%.1f:(%.2f,%.2f,%.0f°)%.0f'%(a,x,y,h,100*b) for a,b,x,y,h in o[::max(1,len(o)//14)]))
print('   ',[(round(e['t'],1),e.get('phase') or e['what'],e.get('why')) for e in ev if e['t']>o[0,0] and not e['what'].startswith(('yield','furn','ts_','tick'))][:7])
