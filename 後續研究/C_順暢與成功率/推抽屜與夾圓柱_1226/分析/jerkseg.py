# arm / base jerk (rms of the third derivative of the 20 Hz filtered path) per part of the trip, to see where it differs
import json,sys,numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'
sys.path.insert(0,'/tmp/claude-1000/s/234175212920/scratchpad/still')
def one(tag):
    R=np.load(D+tag+'_stub.npz')['rows']; ev=json.load(open(D+tag+'_d2w.json'))['events']; t=R[:,0]; tt=np.arange(t[0],t[-1],0.05); q=np.array([np.interp(tt,t,R[:,k]) for k in range(4,10)]).T
    k=np.ones(5)/5; q=np.array([np.convolve(q[:,j],k,'same') for j in range(6)]).T; j=np.r_[np.zeros((3,6)),np.diff(q,3,axis=0)/0.05**3]; a=np.sqrt((j**2).mean(1))
    def T(w,**kw):
        x=[e['t'] for e in ev if e['what']==w and all(e.get(m)==n for m,n in kw.items())]; return x[-1] if x else np.nan
    bi=[e['t'] for e in ev if e['what']=='pick_binned']; c=[('去程到圓柱入盒',T('d2_takeover'),bi[0]),('到拉開抽屜',bi[0],T('pick_dr_pulled')),('放手到俯視',T('pick_dr_pulled'),T('pick_dr_observing')),('夾筆',T('pick_dr_observing'),T('pick_phase',phase='CARRY')),('推抽屜',T('pick_phase',phase='CARRY'),T('pick_dr_closed')),('筆入盒收臂',T('pick_dr_closed'),bi[-1]+4.8),('開回門前',bi[-1]+4.8,T('pick_door_close_start')),('關門',T('pick_door_close_start'),T('pick_door_closed')),('回終點',T('pick_door_closed'),tt[-1]-1)]
    return [(n,(lambda m:float(np.sqrt((a[m]**2).mean())) if m.any() else np.nan)((tt>=x)&(tt<y)),float((a[(tt>=x)&(tt<y)]**2).sum())) for n,x,y in c]
r={g:one(g) for g in sys.argv[1:]}
print('%-16s'%'',*['%12s'%g for g in r])
for i,(n,_,_) in enumerate(next(iter(r.values()))): print('%-10s'%n,*['%6.2f (%3.0f%%)'%(v[i][1],100*v[i][2]/sum(z[2] for z in v)) for v in r.values()])
