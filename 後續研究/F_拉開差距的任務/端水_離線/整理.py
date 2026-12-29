import json,sys,numpy as np
R=json.load(open(sys.argv[1])); G={}
for r in R:
    if 'h_mm' in r: G.setdefault(r['g'],{}).setdefault(r['s'],r)
print({g:len(v) for g,v in G.items()},'算不出來',[(r['g'],r['s'],r['run'],r['ok'],r['err'][:50]) for r in R if 'err' in r])
C=set.intersection(*[set(s for s in v) for v in G.values()]); print('四種都有夾到圓柱的情況',len(C))
nm={'O':'原版','NS':'停車操作','NH':'Holistic','NM':'新版'}
for g in ('O','NS','NH','NM'):
    X=[G[g][s] for s in sorted(C)]; h=np.array([x['h_mm'] for x in X])
    print('%-8s 秒 %.1f 水面最高 中位 %.1f 最大 %.1f 最小 %.1f｜灑 10mm %d 15mm %d 20mm %d /%d｜傾斜 %.1f°｜最大加速 %.2f 均方根 %.3f｜車速 %.3f'%(nm[g],np.mean([x['T'] for x in X]),np.median(h),h.max(),h.min(),(h>10).sum(),(h>15).sum(),(h>20).sum(),len(X),np.median([x['tilt_deg'] for x in X]),np.median([x['a_max'] for x in X]),np.median([x['a_rms'] for x in X]),np.mean([x['base_v'] for x in X])))
