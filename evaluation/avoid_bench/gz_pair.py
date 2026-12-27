"""同樣 60 條路線，原版（avgz7 A）和新版逐條成對比。用法（在 repo 根目錄）：gz_pair.py 後續研究/D_避障比較/data/gazebo_60路線_新版_1227.jsonl"""
import json,sys,math
import numpy as np
from scipy.stats import wilcoxon
A={(r['name'],r['seed']):r for r in map(json.loads,open('後續研究/D_避障比較/data/gazebo_60路線_必要性.jsonl')) if r['method']=='A'}
B={(r['name'],r['seed']):r for r in map(json.loads,open(sys.argv[1]))}
print(len(A),len(B),len(set(A)&set(B)))
def mc(b,c):
    n=b+c; return 1.0 if n==0 else min(1,2*sum(math.comb(n,i) for i in range(min(b,c)+1))/2**n)
for k in('ok','clean'):
    b=sum(A[q][k]>B[q][k] for q in A);c=sum(A[q][k]<B[q][k] for q in A)
    print(k,sum(r[k] for r in A.values()),sum(r[k] for r in B.values()),'orig-only',b,'new-only',c,'p=%.2f'%mc(b,c))
for k in('hit_dyn','hit_sta','hit_act'): print(k,sum(r[k]>0 for r in A.values()),sum(r[k]>0 for r in B.values()))
P_=[q for q in A if A[q]['ok'] and B[q]['ok']]
print('both ok',len(P_))
for k in('T','path','stop','back','zig','go','vyrev','turn','acc','jerk','yawrms','clr_dyn','clr_sta','near','shield','solve_ms','ms99','loc50','rtf'):
    a=np.array([A[q].get(k,np.nan) for q in P_],float);b=np.array([B[q].get(k,np.nan) for q in P_],float)
    m=np.isfinite(a)&np.isfinite(b)
    try:p=wilcoxon(a[m],b[m]).pvalue
    except Exception:p=float('nan')
    print(f'{k:9s} mean {a[m].mean():8.3f} {b[m].mean():8.3f}  med {np.median(a[m]):8.3f} {np.median(b[m]):8.3f}  min {a[m].min():7.3f} {b[m].min():7.3f}  p={p:.1g}')
for q in sorted(A):
    if not(A[q]['clean'] and B[q]['clean']): print(q,[(r['ok'],r['clean'],r['T'],r['path'],r['back'],r['stop'],r['clr_dyn'],r['clr_sta']) for r in(A[q],B[q])])
