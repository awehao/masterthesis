import json,numpy as np,sys,os
from multiprocessing import Pool
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation',M+'src/ammr_wholebody_mpc']
import door_pass_ctrl as P; K=P.K
J=[]
for f in ('後續研究/E_整機協調比較/新情況40種_1228/isaac.jsonl','後續研究/里程誤差/新版整趟_1230/isaac/isaac.jsonl','後續研究/里程誤差/新版整趟_第二輪_1230/isaac/isaac.jsonl','後續研究/里程誤差/伸手途中漂移_1230/isaac/isaac.jsonl'):
    for l in open(M+f):
        r=json.loads(l)
        if r['group']=='NM': J.append((f.split('/')[-3][:8],r['run'],r['lay'],r['seed']))
def one(a):
    try:
        g,r,lay,seed=a; d=M+'evaluation/runs/m8house_d2_unified_%d/'%r; L=np.load(d+'log.npz')['L']; ev=json.load(open(d+'d2_d2w.json'))['events']
        cc=[e for e in ev if e['what']=='pick_phase' and e.get('phase')=='CLOSE']; c=cc[0]; t=c['t']; C=np.array(json.load(open(d+'result.json'))['cyl']['log'],float)
        b0=[e['app'].get('base_goal') for e in ev if e['what']=='pick_app' and e['t']<t][-1]; ls=[e['t'] for e in ev if e['what']=='pick_line_start' and e['t']<t][-1]; att=[e['t'] for e in ev if e['what']=='cyl_attach_committed' and e['t']>t and e['t']<t+4]
        def rel(tt):
            q=L[np.searchsorted(L[:,0],tt)]; y=C[np.argmin(abs(C[:,0]-tt))]; T=K.fk(q[1:10],'link_tcp'); v=y[1:4]-T[:3,3]; return 1e3*v[:2]@T[:2,2],1e3*v[:2]@T[:2,1],q
        a0,l0,q0=rel(t); a1,l1,q1=rel(t+.6); i=np.searchsorted(L[:,0],t); vb=(L[i,1:3]-L[i-30,1:3])/(L[i,0]-L[i-30,0]); u=vb/max(np.hypot(*vb),1e-6); s=float((q0[1:3]-np.array(b0[:2]))@u); cy=C[0,1:3]; reach=np.hypot(*(q0[1:3]-cy)); rel_c=float((q0[1:3]-cy)@u)
        return g,r,lay,seed,bool(att),t-ls,100*s,100*rel_c,100*reach,100*np.hypot(*vb),a0,a1-a0,l0
    except Exception as e: return a+(str(e),)
if __name__=='__main__':
    with Pool(6) as p: R=p.map(one,J)
    B=[r for r in R if len(r)<13]; print('略過',len(B),B[:3]); R=[r for r in R if len(r)==13]; json.dump([[x if not isinstance(x,(np.floating,)) else float(x) for x in r] for r in R],open('/tmp/claude-1000/s/088362368120/scratchpad/past.json','w'))
    ok=[r for r in R if r[4]]; no=[r for r in R if not r[4]]; print('夾到',len(ok),'沒夾到',len(no))
    for nm,i in (('抓取線開始到合爪 s',5),('車過站位 cm',6),('車過圓柱 cm',7),('車離圓柱 cm',8),('車速 cm/s',9),('合爪時前後',10),('合爪 0.6 秒手退多少 mm',11)): a=np.array([r[i] for r in ok]); print(nm,'夾到：中位 %.1f，5–95%% %.1f～%.1f，最大 %.1f'%(np.median(a),*np.percentile(a,[5,95]),a.max()),'｜沒夾到',[round(r[i],1) for r in no])
    print([r[:4] for r in no]); 
    for r in sorted(R,key=lambda r:-r[11])[:12]: print([round(x,1) if isinstance(x,float) else x for x in r])
