"""同樣 60 條路線，原版／新版 × 定位修正前／後 四組一起比。用法（在 repo 根目錄）：gz_four.py"""
import json,math,numpy as np
from scipy.stats import wilcoxon
D='後續研究/D_避障比較/data/'
L=lambda f,m=None:{(r['name'],r['seed']):r for r in map(json.loads,open(D+f)) if m is None or r['method']==m}
G={'O':L('gazebo_60路線_必要性.jsonl','A'),'N':L('gazebo_60路線_新版_1227.jsonl'),'OL':L('gazebo_60路線_定位修好_1227.jsonl','AL'),'NL':L('gazebo_60路線_定位修好_1227.jsonl','TL')}
print({k:len(v) for k,v in G.items()})
for k in('ok','clean'): print(k,{g:sum(r[k] for r in v.values()) for g,v in G.items()})
for k in('hit_dyn','hit_sta','hit_act'): print(k,{g:sum(r[k]>0 for r in v.values()) for g,v in G.items()})
def mc(b,c):
    n=b+c; return 1.0 if n==0 else min(1,2*sum(math.comb(n,i) for i in range(min(b,c)+1))/2**n)
for a,b in(('O','OL'),('N','NL'),('OL','NL')):
    print('==',a,b)
    A,B=G[a],G[b]
    for k in('ok','clean'):
        x=sum(A[q][k]>B[q][k] for q in A);y=sum(A[q][k]<B[q][k] for q in A);print(k,a,'only',x,b,'only',y,'p=%.2f'%mc(x,y))
    P=[q for q in A if A[q]['ok'] and B[q]['ok']];print('both ok',len(P))
    for k in('T','path','stop','vyrev','jerk','clr_dyn','clr_sta','near','shield','solve_ms','ms99','loc50','loc95'):
        u=np.array([A[q].get(k,np.nan) for q in P],float);v=np.array([B[q].get(k,np.nan) for q in P],float);m=np.isfinite(u)&np.isfinite(v)
        try:p=wilcoxon(u[m],v[m]).pvalue
        except Exception:p=float('nan')
        print(f'{k:9s} mean {u[m].mean():8.3f} {v[m].mean():8.3f} med {np.median(u[m]):8.3f} {np.median(v[m]):8.3f} p={p:.1g}')
print('not clean')
for q in sorted(G['O']):
    if not all(v[q]['clean'] for v in G.values()): print(q,{g:(v[q]['ok'],v[q]['clean'],v[q]['hit_dyn'],v[q]['hit_sta'],v[q]['T'],v[q].get('loc95'),v[q]['clr_dyn'],v[q]['clr_sta']) for g,v in G.items()})
for g,v in G.items(): 
    l=np.array([r.get('loc95',np.nan) for r in v.values()],float);print(g,'loc95 med',np.nanmedian(l),'max',np.nanmax(l),'>0.3',(l>0.3).sum(),'>1',(l>1).sum())
