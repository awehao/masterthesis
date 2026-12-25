#!/usr/bin/env python3
"""避障比較報表（Markdown）：report.py --base old --methods none,old,... [--fam n1] FILE.jsonl...
每一列只用「所有列出的方法都有跑」的同一組案例（情境＋種子）。檢定都和 --base 成對比：乾淨到達＝McNemar 精確（雙尾）；時間（兩者都到達）、貼近秒數＝Wilcoxon。"""
import argparse
import glob
import json
import math

import warnings

import numpy as np
from scipy.stats import wilcoxon

warnings.filterwarnings('ignore')
ap = argparse.ArgumentParser()
ap.add_argument('files', nargs='+')
ap.add_argument('--base', default='old')
ap.add_argument('--methods', default='')
ap.add_argument('--fam', default='')
ap.add_argument('--names', default='')
ap.add_argument('--label', default='')                               # 方法->顯示名;方法->顯示名
a = ap.parse_args()
R = {}
for f in [g for x in a.files for g in glob.glob(x)]:
    for l in open(f):
        o = json.loads(l)
        if 'err' not in o and (not a.fam or o['fam'] in a.fam.split(',')) and (not a.names or o['name'] in a.names.split(',')):
            R[(o['fam'], o['name'], o['seed'], o['method'])] = o
M = (a.methods.split(';') if ';' in a.methods else a.methods.split(',')) if a.methods else sorted({k[3] for k in R})
LB = dict(x.split('->', 1) for x in a.label.split(';') if '->' in x)
C = sorted(c for c in {k[:3] for k in R} if all((*c, m) in R for m in M))
g = lambda m, q: np.array([R[(*c, m)].get(q, np.nan) for c in C], float)   # noqa: E731


def mcnemar(x, y):
    b, c = int(((x == 1) & (y == 0)).sum()), int(((x == 0) & (y == 1)).sum())
    n = b + c
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def wil(x, y):
    d = x - y
    return 1.0 if len(d) < 6 or not np.any(np.abs(d) > 1e-9) else float(wilcoxon(x, y).pvalue)


p_ = lambda p: '' if p >= 0.05 else ('*' if p >= 0.01 else '**')       # noqa: E731
print(f'案例 {len(C)} 個（每種做法各跑一次、同一組情境與雜訊種子）；*＝和「{LB.get(a.base, a.base)}」成對比 p<0.05，**＝p<0.01\n')
print('| 做法 | 到達 | 乾淨到達 | 撞人（其中車主動撞） | 時間差 s（對基準，兩者都到） | 貼近行人 <0.2 m（s） | 最近距離中位 m | 走走停停 次 | 左右反轉 次 | 往回走 m | Shield 介入 % | 計算 ms 中位／p99 |')
print('|---|---|---|---|---|---|---|---|---|---|---|---|')
for m in M:
    ok, cl = g(m, 'ok'), g(m, 'clean')
    b = (g(a.base, 'ok') == 1) & (ok == 1)
    dT = g(m, 'T')[b] - g(a.base, 'T')[b]
    s = lambda q, f='{:.1f}': (f.format(np.nanmean(g(m, q))) + ('' if m == a.base else p_(wil(g(m, q), g(a.base, q)))))   # noqa: E731
    print(f"| {LB.get(m, m)} | {int(ok.sum())} | {int(cl.sum())}{'' if m == a.base else p_(mcnemar(cl, g(a.base, 'clean')))} | {int(g(m, 'hit_dyn').sum())}（{int(np.nansum(g(m, 'hit_act')))}） | "
          f"{'基準' if m == a.base else f'{dT.mean():+.1f}{p_(wil(g(m, chr(84))[b], g(a.base, chr(84))[b]))}'} | {s('near')} | {np.median(g(m, 'clr_dyn')):.2f} | {s('go')} | {s('vyrev')} | {s('back', '{:.2f}')} | "
          f"{100 * np.nanmean(g(m, 'shield')):.0f} | {np.median(g(m, 'ms50')):.1f}／{np.percentile(g(m, 'ms99'), 90):.1f} |")
print()
print('沒有乾淨到達的原因：' + '；'.join(f"{LB.get(m, m)} 撞人 {int(g(m, 'hit_dyn').sum())}、撞物 {int(g(m, 'hit_sta').sum())}、卡住 {int(((g(m, 'ok') == 0)).sum())}" for m in M))
