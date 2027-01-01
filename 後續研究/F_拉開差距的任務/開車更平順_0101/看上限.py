"""第 1 步的結果。用法：看上限.py <資料名> …"""
import json, os, re, sys
from math import comb
import numpy as np
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data'); R = [json.loads(l) for a in sys.argv[1:] for l in open(os.path.join(D, a + '.jsonl'))]; print('出錯', sum('err' in r for r in R)); R = [r for r in R if 'err' not in r]
f = lambda r: int((re.search(r'-amx(\d+)', r['req']) or [0, 0])[1]); T = {}
for r in R: T.setdefault(f(r), {})[(r['name'], r['seed'])] = r
B = T[0]
for n in sorted(T):
    A = T[n]; ks = [k for k in A if k in B]; h = lambda X, k: X[k]['hit_dyn'] > 0; a, b = sum(h(A, k) and not h(B, k) for k in ks), sum(h(B, k) and not h(A, k) for k in ks); p = min(1., 2 * sum(comb(a + b, i) for i in range(min(a, b) + 1)) / 2 ** (a + b)) if a + b else 1.
    d = [A[k]['T'] - B[k]['T'] for k in ks if A[k]['ok'] and B[k]['ok']]; t0 = np.mean([B[k]['T'] for k in ks]); q = np.array([r['hard'] for r in A.values()])
    print('上限 %s：%d 段 走到 %d 碰到人 %d（起點 %d 回程 %d）只有它 %d 只有原來 %d p=%.3f｜離人<20cm %d 撞靜物 %d｜時間差 %+.2f s（%+.1f%%）｜急加減速 >1：每段 %.2f 次、>2：%.2f 次、最大 中位 %.2f｜手臂不動水晃高中位 %.1f' % ('%.1f' % (n / 10) if n else '原來', len(A), sum(r['ok'] for r in A.values()), sum(h(A, k) for k in A), sum(h(A, k) for k in A if k[0] == 'start'), sum(h(A, k) for k in A if k[0] == 'home'), a, b, p, sum(r['clr_dyn'] < .2 for r in A.values()), sum(r['hit_sta'] > 0 for r in A.values()), np.mean(d), 100 * np.mean(d) / t0, q[:, 0].mean(), q[:, 1].mean(), np.median(q[:, 3]), np.median([r['cup'][0] for r in A.values()])))
