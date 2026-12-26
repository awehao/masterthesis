"""車停著時手在動／都不動的時間：整趟快速模擬版。用法：still_q.py TAG…（-v 列出每一段）"""
import json,sys,collections,numpy as np
D='/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/'; v_='-v' in sys.argv; tags=[a for a in sys.argv[1:] if a!='-v']
def one(tag):
    R=np.load(D+tag+'_stub.npz')['rows']; ev=json.load(open(D+tag+'_d2w.json'))['events']; dt0=float(np.median(np.diff(R[:,0]))); R=R[::max(1,int(round(0.05/dt0)))]
    t=R[:,0]; q=R[:,4:10]; k,dt=np.ones(7)/7,float(np.median(np.diff(t)))
    v=np.r_[np.hypot(np.diff(R[:,1]),np.diff(R[:,2]))/np.diff(t),0]; w=np.r_[np.abs(np.diff(np.unwrap(R[:,3])))/np.diff(t),0]; qd=np.r_[np.abs(np.diff(q,axis=0)).max(1)/np.diff(t),0]; v,w,qd=(np.convolve(a,k,'same') for a in (v,w,qd))
    t0=[e['t'] for e in ev if e['what']=='d2_takeover'][0]; P=[(t0,'走到門把','')]
    for e in ev:
        if e['what']=='bind_committed': P.append((e['t'],'開門',''))
        elif e['what']=='release_committed': P.append((e['t'],'穿門',''))
        elif e['what'] in('pick_start','pick_phase'): P.append((e['t'],e.get('phase') or 'START',str(e.get('obj') or e.get('task') or '')))
    P.sort(key=lambda z:z[0]); T=np.array([p[0] for p in P]); st,am=(v<0.02)&(w<0.03)&(t>=t0),qd>0.05; lab=np.maximum(np.searchsorted(T,t,'right')-1,0); out=[]
    for kind,m in(('手動',st&am),('都停',st&~am)):
        for j in range(len(P)):
            n=dt*(m&(lab==j)).sum()
            if n>=0.4: out.append((P[j][0],P[j][1],P[j][2],kind,n))
    return sorted(out),{a:dt*m.sum() for a,m in(('手動',st&am),('都停',st&~am))},t[-1]-t0
for g in tags:
    o,tot,T=one(g); a=[e['t'] for e in json.load(open(D+g+'_d2w.json'))['events'] if e['what']=='pick_dr_pulled']; c=[e['t'] for e in json.load(open(D+g+'_d2w.json'))['events'] if e['what']=='pick_dr_closed']
    dr=sum(x[4] for x in o if a and c and a[0]-8<x[0]<c[-1]+0.1)
    print('%-9s 整趟 %.0f s  車停著：手在動 %.1f、都不動 %.1f；其中抽屜段 %.1f'%(g,T,tot['手動'],tot['都停'],dr))
    if v_: [print('   t%6.1f %-10s %-9s %s %.1f'%x) for x in o]
