#!/usr/bin/env python3
"""對照台結果彙整：summ.py [--by fam|name] [--sc] FILE.jsonl...（同一情境＋種子＋方法只取最後一筆）"""
import collections
import glob
import json
import sys

import numpy as np

a = sys.argv[1:]
by = a[a.index('--by') + 1] if '--by' in a else 'fam'
F = [f for x in a if x.endswith('.jsonl') for f in glob.glob(x)]
R = {}
for f in F:
    for l in open(f):
        o = json.loads(l)
        if 'err' in o:
            print('錯誤', o['fam'], o['name'], o['seed'], o['method'], o['err'][:90])
            continue
        R[(o['fam'], o['name'], o['seed'], o['method'])] = o
B = lambda m: m.split('@')[0].split('-')[0].split(':')[0]                  # noqa: E731
ORD = ['none', 'old', 'old_kf', 'vo', 'mppi', 'dp', 'topo']
keyf = lambda o: (o['fam'] if by == 'fam' else o['fam'] + '/' + o['name'])   # noqa: E731
D = collections.defaultdict(list)
for o in R.values():
    D[(keyf(o), o['method'])].append(o)
S = collections.defaultdict(set)                                      # 該族每個方法都有的案例 ⇒ 成對比較
for (k, m), v in D.items():
    c = {(o['name'], o['seed']) for o in v}
    S[k] = c if not S[k] else S[k] & c
print('情境族        方法                            趟  到達 乾淨 撞人(主動) 撞物  時間s(都到達者)  行人最近m  <0.2m秒 往回m 轉向rad 停頓s 加速度 換選擇 蛇行 走停 左右反轉 介入% Shield%  層ms 中位/p99/最大')
for (k, m), v in sorted(D.items(), key=lambda x: (x[0][0], ORD.index(B(x[0][1])) if B(x[0][1]) in ORD else 9, x[0][1])):
    v = [o for o in v if (o['name'], o['seed']) in S[k]]
    if not v:
        continue
    g = lambda q: np.array([o[q] for o in v], float)                  # noqa: E731
    gz = lambda q: np.mean([o.get(q, float('nan')) for o in v])       # noqa: E731
    al = {c for c in S[k] if all(any((o['name'], o['seed']) == c and o['ok'] for o in D[(k, mm)]) for kk, mm in D if kk == k)}
    T = [o['T'] for o in v if (o['name'], o['seed']) in al]
    print(f"{k:<12} {m:<30} {len(v):>3}  {int(g('ok').sum()):>3} {int(g('clean').sum()):>4} {int(g('hit_dyn').sum()):>3}({int(np.nansum([o.get('hit_act', 0) for o in v]))})   {int(g('hit_sta').sum()):>4}   {np.mean(T) if T else float('nan'):6.1f} (n={len(T)})   {np.median(g('clr_dyn')):5.2f}   {g('near').mean():5.1f}  {g('back').mean():5.2f}  {g('turn').mean():5.1f}  {g('stop').mean():5.1f}  {g('acc').mean():.3f}  {g('sw').mean():5.1f} {gz('zig'):4.1f} {gz('go'):4.1f}   {gz('vyrev'):5.1f}   {100 * g('act').mean():4.0f}  {100 * g('shield').mean():4.0f}    {np.median(g('ms50')):.2f}/{np.percentile(g('ms99'), 90):.1f}/{g('msmax').max():.1f}")
