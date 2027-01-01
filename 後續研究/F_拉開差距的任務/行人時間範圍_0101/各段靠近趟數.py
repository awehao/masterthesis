import json,numpy as np
from math import comb
rows=json.load(open('後續研究/F_拉開差距的任務/行人時間範圍_0101/分段統計.json'))
N=['起點區','客廳到茶几','往抽屜','回程']
def fis(a,n,b,m):
    K=a+b;T=n+m; pr=lambda x: comb(n,x)*comb(m,K-x)/comb(T,K); p0=pr(a); return sum(pr(x) for x in range(max(0,K-m),min(n,K)+1) if pr(x)<=p0*(1+1e-9))
M={m:[r for r in rows if r['m']==m] for m in ('new','stop','holistic','rl')}
for k in range(4):
    print(N[k])
    for m,A in M.items():
        v=np.array([r['mins'][k] for r in A if r['mins'][k] is not None]); print('  %-9s n=%d'%(m,len(v)),' '.join('≤%.2f:%2d'%(c,(v<=c).sum()) for c in (.5505,.6,.65,.7,.75,.8,.9)),'10%%位 %.2f'%np.percentile(v,10))
t={m:{(r['ex'],r['seed']):min(x for x in r['mins'] if x is not None)<=0.5505 for r in A} for m,A in M.items()}
for o in ('stop','holistic','rl'):
    ks=[k for k in t['new'] if k in t[o]]; a=sum(t['new'][k] and not t[o][k] for k in ks); b=sum(t[o][k] and not t['new'][k] for k in ks); n=a+b
    p=min(1,2*sum(comb(n,i) for i in range(min(a,b)+1))/2**n) if n else 1
    print('整趟碰到人 新版對',o,len(ks),'只有新版',a,'只有它',b,'p=%.3f'%p)
