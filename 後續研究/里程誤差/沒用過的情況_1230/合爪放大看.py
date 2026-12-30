import json,numpy as np,sys
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import door_pass_ctrl as P; K=P.K
for run in sys.argv[1:]:
    d='evaluation/runs/m8house_d2_unified_%s/'%run; z=np.load(d+'log.npz'); L=z['L']; c=[str(x) for x in z['cols']]; f=[c.index('finger1'),c.index('finger2')]; ev=json.load(open(d+'d2_d2w.json'))['events']; o=np.array(json.load(open(d+'odo.json'))['log']); cy=json.load(open(d+'result.json'))['cyl']; C=np.array(cy['log'],float)
    e=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE'][0]; t=e['t']; W=np.load(d+'d2_d2w.npz')['rows']
    print(run,cy['log_cols'],'合爪',t); T0=K.fk(L[np.searchsorted(L[:,0],t)][1:10],'link_tcp'); ax=T0[:2,2]; ay=T0[:2,1]; y0=C[np.argmin(abs(C[:,0]-t))][1:3]
    for dt in (-.6,-.3,0,.1,.2,.3,.35,.4,.45,.5,.55,.6,.65,.7,.8,1.0,1.5):
        l=L[np.searchsorted(L[:,0],t+dt)]; T=K.fk(l[1:10],'link_tcp'); y=C[np.argmin(abs(C[:,0]-t-dt))]; h=T[:2,3]-y0; g=y[1:3]-y0; k=np.argmin(abs(o[:,0]-t-dt)); er=1e3*(o[k,4:6]-o[k,1:3])
        print('%5.2f 手前後%6.1f 左右%5.1f 高%.4f｜柱前後%6.1f 左右%5.1f'%(dt,1e3*h@ax,1e3*h@ay,T[2,3],1e3*g@ax,1e3*g@ay),'柱其他',np.round(y[3:],3).tolist(),'指',np.round(1e3*l[f],1).tolist(),'里程誤差',np.round([er@ax,er@ay],1).tolist(),'工具z',np.round(T[2,2],2))
