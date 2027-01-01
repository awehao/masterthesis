"""來回換邊修正：篩選／確認的結果。用法：看結果.py <資料名> [第 5 輪檔（核對開關關著逐段相同）]"""
import json, os, sys
from math import comb
import numpy as np
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')
R = [json.loads(l) for l in open(os.path.join(D, sys.argv[1] + '.jsonl'))]; E = [r for r in R if 'err' in r]; R = [r for r in R if 'err' not in r]
K = ('HOLD_SIDE=', 'REL_PASS='); ky = lambda m: next((k for k in K if k in m), None)      # 兩種修正都用這支看
ms = sorted({r['req'] for r in R}, key=lambda m: (ky(m) is not None, m)); N = {m: '新版' if ky(m) is None else '修正 %s%s' % (ky(m), m.split(ky(m))[1][0]) for m in ms}
T = {m: {(r['fam'], r['name'], r['seed']): r for r in R if r['req'] == m} for m in ms}; B = T[ms[0]]
sg = lambda a, b: min(1.0, 2 * sum(comb(a + b, i) for i in range(min(a, b) + 1)) / 2 ** (a + b)) if a + b else 1.0
print('出錯', len(E))
for m in ms:
    A = T[m]; ks = [k for k in A if k in B]; h = lambda X, k: X[k]['hit_dyn'] > 0
    a, b = sum(h(A, k) and not h(B, k) for k in ks), sum(h(B, k) and not h(A, k) for k in ks)
    d = np.array([A[k]['T'] - B[k]['T'] for k in ks if A[k]['ok'] and B[k]['ok']]); t0 = np.mean([B[k]['T'] for k in ks if A[k]['ok'] and B[k]['ok']])
    f = np.array([A[k]['flips'] for k in A])
    print('%s 段數 %d 走到 %d 碰到人 %d（起點 %d 回程 %d）｜只有它 %d 只有新版 %d p=%.3f｜離人<20cm %d｜撞靜物 %d｜換邊合計 %d、≥3 次 %d 段｜時間差 %+.2f s（%+.1f%%）｜加速度 %.3f｜結果不同的段 %d' % (
        N[m], len(A), sum(r['ok'] for r in A.values()), sum(h(A, k) for k in A), sum(h(A, k) for k in A if k[1] == 'start'), sum(h(A, k) for k in A if k[1] == 'home'), a, b, sg(a, b),
        sum(r['clr_dyn'] < .2 for r in A.values()), sum(r['hit_sta'] > 0 for r in A.values()), f.sum(), (f >= 3).sum(), d.mean(), 100 * d.mean() / t0, np.mean([r['acc'] for r in A.values()]), sum(abs(A[k]['T'] - B[k]['T']) > 1e-9 or abs(A[k]['clr_dyn'] - B[k]['clr_dyn']) > 1e-9 for k in ks)))
if len(sys.argv) > 2:
    O = {(r['fam'], r['name'], r['seed']): r for r in map(json.loads, open(sys.argv[2])) if 'err' not in r and r['req'] == ms[0]}
    ks = [k for k in B if k in O]; print('開關關著對第 5 輪：同一段 %d，時間和最近距離都相同 %d' % (len(ks), sum(O[k]['T'] == B[k]['T'] and O[k]['clr_dyn'] == B[k]['clr_dyn'] for k in ks)))
