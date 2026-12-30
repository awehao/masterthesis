import json,numpy as np,sys
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import door_pass_ctrl as P; K=P.K
R=[json.loads(l) for l in open('後續研究/里程誤差/沒用過的情況_1230/isaac/isaac.jsonl')]
print('合爪時：圓柱相對手 前後/左右 mm，合爪後0.3 0.6；里程誤差變化（開始抓取線→合爪、合爪→+0.6）；手在估計位置的誤差；最後三次更新')
for r in R:
    d='evaluation/runs/m8house_d2_unified_%d/'%r['run']; L=np.load(d+'log.npz')['L']; ev=json.load(open(d+'d2_d2w.json'))['events']; o=np.array(json.load(open(d+'odo.json'))['log'])
    c=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE'][0]; t=c['t']; C=np.array(json.load(open(d+'result.json'))['cyl']['log'],float)
    def rel(tt):
        q=L[np.searchsorted(L[:,0],tt)]; y=C[np.argmin(abs(C[:,0]-tt))]; T=K.fk(q[1:10],'link_tcp'); v=y[1:4]-T[:3,3]; return [round(1e3*float(v[:2]@T[:2,2]),1),round(1e3*float(v[:2]@T[:2,1]),1)]
    er=lambda tt:(lambda k:1e3*(o[k,4:6]-o[k,1:3]))(np.argmin(abs(o[:,0]-tt)))
    ls=[e['t'] for e in ev if e['what']=='pick_line_start' and e['t']<t][-1]; T=K.fk(L[np.searchsorted(L[:,0],t)][1:10],'link_tcp'); H=lambda v:[round(float(v@T[:2,2]),1),round(float(v@T[:2,1]),1)]
    up=[e['d_mm'] for e in ev if e['what']=='pick_retarget' and e['t']<t+.1][-3:]
    print(r['lay'],r['seed'],r['run'],r['verdict'][:4],rel(t),rel(t+.3),rel(t+.6),'里程變',H(er(t)-er(ls)),H(er(t+.6)-er(t)),'手誤差',c['ep_mm'],c['err_mm'],up)
