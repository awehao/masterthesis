"""第 2b 題的結果。用法：看磨平.py <資料名> …"""
import json, os, re, sys
from math import comb
import numpy as np
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data'); R = [json.loads(l) for a in sys.argv[1:] for l in open(os.path.join(D, a + '.jsonl'))]; print('出錯', sum('err' in r for r in R)); R = [r for r in R if 'err' not in r]
f = lambda r: int((re.search(r'-fir(\d+)', r['req']) or [0, 0])[1]); T = {}
for r in R: T.setdefault(f(r), {})[(r['name'], r['seed'])] = r
B = T[0]
for n in sorted(T):
    A = T[n]; ks = [k for k in A if k in B]; h = lambda X, k: X[k]['hit_dyn'] > 0; a, b = sum(h(A, k) and not h(B, k) for k in ks), sum(h(B, k) and not h(A, k) for k in ks); p = min(1., 2 * sum(comb(a + b, i) for i in range(min(a, b) + 1)) / 2 ** (a + b)) if a + b else 1.
    c = np.array([r['cup'] for r in A.values()]); d = [A[k]['T'] - B[k]['T'] for k in ks if A[k]['ok'] and B[k]['ok']]
    print('平滑窗 %.1f s：%d 段 走到 %d 碰到人 %d（起點 %d 回程 %d）只有它 %d 只有原來 %d p=%.3f｜離人<20cm %d 撞靜物 %d｜時間差 %+.2f s｜手臂不動：晃高中位 %.1f、>10 mm %d 段（%.0f%%）' % (n * .05, len(A), sum(r['ok'] for r in A.values()), sum(h(A, k) for k in A), sum(h(A, k) for k in A if k[0] == 'start'), sum(h(A, k) for k in A if k[0] == 'home'), a, b, p, sum(r['clr_dyn'] < .2 for r in A.values()), sum(r['hit_sta'] > 0 for r in A.values()), np.mean(d), np.median(c[:, 0]), (c[:, 0] > 10).sum(), 100 * (c[:, 0] > 10).mean()))
c = np.array([r['cup'] for r in B.values()])
for i, w in ((1, .3), (3, .5), (5, .7)): print('車照原來開、手臂抵消 %.1f s：晃高中位 %.1f、>10 mm %d 段｜手要動 中位 %.0f 最多 %.0f mm' % (w, np.median(c[:, i]), (c[:, i] > 10).sum(), np.median(c[:, i + 1]), c[:, i + 1].max()))
