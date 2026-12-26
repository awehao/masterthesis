# 各版本在同一批格局：有沒有夾住、合爪時刻、最後差多少、合爪期間滑多少
import json, os, sys, numpy as np
F='/tmp/claude-1000/s/234175212920/scratchpad/div/first/'; V=sys.argv[1:] or ['K24','K0','K1','K3']; D={}; SK={}
for g in V:
    if not os.path.exists(F+g+'.jsonl'): continue
    for l in open(F+g+'.jsonl'):
        r=json.loads(l)
        if r.get('meta'):
            if r.get('skip') : SK[r['i']]=r['skip']
            continue
        if r.get('k')!=0: continue
        x=dict(r); T=r.get('t_close'); f=F+'scenes_%s/Z_%d.npz'%(g,r['i'])
        if T is not None and os.path.exists(f):
            Z=np.load(f,allow_pickle=True)['Z']; m=(Z[:,0]>=T)&(Z[:,0]<=T+0.9); x['sl']=np.abs(Z[m,1]).max(); x['sw']=np.abs(Z[m,2]).max(); u=Z[(Z[:,0]>=T-0.6)&(Z[:,0]<=T+0.9)]; vw=np.c_[np.cos(u[:,6])*u[:,13]-np.sin(u[:,6])*u[:,14], np.sin(u[:,6])*u[:,13]+np.cos(u[:,6])*u[:,14]]; x['turn']=np.degrees(np.ptp(np.unwrap(np.arctan2(vw[:,1],vw[:,0])))); y=np.unwrap(Z[Z[:,0]<=T,6]); x['yw']=float(np.degrees(max(0.0,(y-y[0]).max()-max(0.0,y[-1]-y[0]), (y[0]-y).max()-max(0.0,y[0]-y[-1]))))
        D.setdefault(r['i'],{})[g]=x
print('格局  '+' | '.join('%-34s'%(g+' 合爪s 差mm 沿/左右 轉向') for g in V))
def c(x):
    if x is None: return '%-34s'%'-'
    if x.get('t_close') is None: return '%-34s'%('沒合爪 '+str(x['end'])[:22])
    return '%5.1f %5.1f  %4.1f/%4.1f %4.0f %-6s'%(x['t_close'],x.get('short',99) or 0,x.get('sl',9),x.get('sw',9),x.get('turn',0),'' if x['end']=='ok' and (x.get('short') or 0)<=5.5 else '✗')+' '*2
for i in sorted(D): print('%4d  '%i+' | '.join(c(D[i].get(g)) for g in V))
ids=[i for i in D if all(g in D[i] for g in V)]; ok=lambda x: x['end']=='ok' and (x.get('short') if x.get('short') is not None else 99)<=5.5
print('都跑過 %d 種；'%len(ids)+'；'.join('%s 夾住 %d'%(g,sum(ok(D[i][g]) for i in ids)) for g in V))
b=[i for i in ids if all(ok(D[i][g]) for g in V)]
for k,n in (('t_close','合爪 s'),('t_bm','抬起 s'),('sl','沿伸手滑 mm'),('sw','左右滑 mm'),('ja','手臂急動'),('jb','底盤急動'),('yw','車頭轉錯 度')):
    print('  %-10s'%n+'  '.join('%s %.2f（最差 %.2f）'%(g,np.mean([D[i][g][k] for i in b]),np.max([D[i][g][k] for i in b])) for g in V) if b else '')
