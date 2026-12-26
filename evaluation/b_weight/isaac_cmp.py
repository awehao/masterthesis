#!/usr/bin/env python3
"""Isaac 交錯批次的比較表（12/25）。用法：isaac_cmp.py <isaac.jsonl>[,第二個格局的 isaac.jsonl] [基準組，預設 O]（多個檔時種子寫成 A1、B1，只跟同一格局同一種子配對）
--md：印成報告用的表（原本對新版）。
成功率用每個種子的第一次；時間、平順、離人只比「同一種子兩組都成功」的（Howard 11/28：只比成功趟）。平順的算法同替身（mission_score._smooth）。"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mission_score as MS                                            # noqa: E402

RUNS = os.path.join(os.path.dirname(HERE), 'runs')


def extra(r):
    """從 100 Hz 紀錄補：到關好回程門的時間、底盤與手臂急動（交接→門關好）、離行人最近（車身到人表面）。"""
    m = r.get('marks') or {}
    o = dict(T=None if not m.get('door_closed') or not m.get('takeover') else m['door_closed'] - m['takeover'],
             clr=None if r.get('walk_dmin') is None else r['walk_dmin'] - 0.55)
    try:
        z = np.load(os.path.join(RUNS, 'm8house_d2_unified_%d' % r['run'], 'log.npz'))
        L = z['L']
        c = [str(x) for x in z['cols']].index('ux')
        L = L[(L[:, 0] >= m['takeover']) & (L[:, 0] <= m['door_closed'])]
        s = MS._smooth(np.c_[L[:, :10], np.zeros(len(L)), L[:, c:c + 3]])   # 欄位排成同替身（第 11–13 欄＝底盤命令）
        o.update(jb=s['jerk_base_rms'], ja=s['jerk_arm_rms'])
    except Exception:                                                 # noqa: BLE001
        o.update(jb=None, ja=None)
    return o


def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 1.0
    p, d = k / n, 1 + z * z / n
    c, h = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (c - h) / d, (c + h) / d


def fisher(a, b, c, d):
    n, r, k = a + b + c + d, a + b, a + c
    p = lambda x: math.comb(r, x) * math.comb(n - r, k - x) / math.comb(n, k)   # noqa: E731
    return sum(p(x) for x in range(max(0, k - (n - r)), min(r, k) + 1) if p(x) <= p(a) * (1 + 1e-9))


ROWS = (('T', '到關好門 s', 1), ('mission_s', '整趟 s', 1), ('still_s', '車停著 s', 1), ('clr', '離行人最近 m（車身到人）', 2), ('lat_flips', '左右來回 次', 0),
        ('yaw_flips', '車頭來回 次', 0), ('jb', '底盤急動', 2), ('ja', '手臂急動', 2))


def ok(r):
    return str(r.get('verdict', '')).startswith('OK')


def load(fs):
    """[jsonl,…] → ({組: {種子: 第一次的紀錄（含 extra）}}, {組: [系統失敗的趟號]})"""
    R = []
    for i, f in enumerate(fs):
        for x in open(f):
            r = json.loads(x)
            if len(fs) > 1:
                r['seed'] = '%s%02d' % ('ABCD'[i], r['seed'])
            R.append(r)
    if len(fs) == 1 and len({r.get('lay') for r in R}) > 1:            # 一個檔裡有兩個格局（12/26 定案批次）：種子寫成 A01、B01
        for r in R:
            r['seed'] = '%s%02d' % (r.get('lay') or 'A', r['seed'])
    G, SYS = {}, {}
    for r in R:
        if any(x in str(r.get('verdict', '')) for x in ('no_data', 'not_ready', '分析失敗')):
            SYS.setdefault(r['group'], []).append(r['run'])           # 系統失敗（Isaac 沒起來、時序沒準備好）：跟受測的控制無關，不算在成功率裡，另外列出
            continue
        G.setdefault(r['group'], {}).setdefault(r['seed'], r)         # 只取第一次
    for g in G:
        for r in G[g].values():
            r.update(extra(r))
    return G, SYS


def md(fs, base='O', new='C16', names=('原本', '新版')):
    """報告用的表：成功率、同種子配對的時間／平順／離人；後面附失敗的趟。"""
    from scipy.stats import wilcoxon
    G, SYS = load(fs)
    if base not in G or new not in G:
        return '（還沒有結果）'
    A, B = G[base], G[new]
    ks = [s for s in sorted(A) if s in B]                             # 兩組都跑過的種子才比，跑到一半也不會偏
    na, nb = sum(ok(A[s]) for s in ks), sum(ok(B[s]) for s in ks)
    o = ['| Isaac，有行人，同種子配對 | %s | %s | 差 |' % names, '|---|---|---|---|',
         '| 整趟成功（每個種子第一次） | %d／%d | %d／%d | %s |' % (na, len(ks), nb, len(ks), 'p＝%.2f' % fisher(nb, len(ks) - nb, na, len(ks) - na) if na != nb else '一樣')]
    kk = [s for s in ks if ok(A[s]) and ok(B[s])]
    for n, lb, f in ROWS:
        x = np.array([q for q in ((A[s].get(n), B[s].get(n)) for s in kk) if None not in q], float)
        if not len(x):
            continue
        d = x[:, 1] - x[:, 0]
        p = wilcoxon(d).pvalue if len(d) >= 5 and np.any(d) else float('nan')
        w = int((d > 0).sum()) if n == 'clr' else int((d < 0).sum())
        o.append('| %s | %.*f | %.*f | %+.*f（%d／%d 較好%s） |' % (lb, f, x[:, 0].mean(), f, x[:, 1].mean(), f, d.mean(), w, len(d), '' if math.isnan(p) else '，p＝%.3f' % p if p >= 0.001 else '，p＜0.001'))
    x = [(min(v[s]['clr'] for s in kk if v[s].get('clr') is not None)) for v in (A, B)] if kk else None
    if x:
        o.append('| 最近的那一趟 m | %.2f | %.2f | |' % tuple(x))
    o += ['', '時間、平順、離人只比兩組都成功的 %d 個種子。' % len(kk)]
    for v, nm in ((A, names[0]), (B, names[1])):
        bad = ['%s 第 %s 趟 %s' % (s, v[s]['run'], v[s]['verdict']) for s in ks if not ok(v[s])]
        if bad:
            o.append('- %s失敗：%s' % (nm, '；'.join(bad)))
    if any(SYS.get(g) for g in (base, new)):
        o.append('- 系統沒起來、不計：%s' % '、'.join('第 %s 趟' % r for g in (base, new) for r in SYS.get(g, [])))
    return '\n'.join(o)


def main():
    from scipy.stats import wilcoxon
    a = [x for x in sys.argv[1:] if x != '--md']
    fs = a[0].split(',')
    if '--md' in sys.argv:
        print(md(fs, *a[1:3]))
        return
    base = a[1] if len(a) > 1 else 'O'
    G, SYS = load(fs)
    kb, nb = (sum(ok(r) for r in G[base].values()), len(G[base])) if base in G else (0, 0)
    print('== 成功率（每個種子第一次）')
    for g, v in G.items():
        k, n = sum(ok(r) for r in v.values()), len(v)
        lo, hi = wilson(k, n)
        bad = '；'.join('種子 %s（第 %s 趟）%s' % (s, r['run'], r['verdict']) for s, r in sorted(v.items()) if not ok(r))
        print('%-4s %d/%d（95%% %.0f–%.0f%%）%s%s' % (g, k, n, 100 * lo, 100 * hi, '' if g == base or not nb else ' 對 %s p=%.3f' % (base, fisher(k, n - k, kb, nb - kb)), '｜' + bad if bad else ''))
    if SYS:
        print('系統失敗（不計）：', SYS)
    if base not in G:
        return
    rng = np.random.default_rng(0)
    for g, v in G.items():
        if g == base:
            continue
        ks = [s for s in sorted(v) if s in G[base] and ok(v[s]) and ok(G[base][s])]
        print('== %s 對 %s：兩組都成功的種子 %s' % (g, base, ks))
        for n, lb, f in (('T', '交接→回程門關好 s', 1), ('mission_s', '整趟 s', 1), ('jb', '底盤急動', 2), ('ja', '手臂急動', 2), ('clr', '離行人最近 m', 2), ('lat_flips', '左右來回', 1), ('yaw_flips', '車頭來回', 1), ('still_s', '車停著 s', 1)):
            x = [(G[base][s].get(n), v[s].get(n)) for s in ks]
            x = np.array([q for q in x if None not in q], float)
            if not len(x):
                continue
            d = x[:, 1] - x[:, 0]
            ci = np.percentile([d[rng.integers(0, len(d), len(d))].mean() for _ in range(4000)], [2.5, 97.5])
            p = wilcoxon(d).pvalue if len(d) >= 5 and np.any(d) else float('nan')
            print('   %-14s %.*f → %.*f，差 %+.*f [%+.*f, %+.*f]%s' % (lb, f, x[:, 0].mean(), f, x[:, 1].mean(), f, d.mean(), f, ci[0], f, ci[1], '' if math.isnan(p) else ' p=%.3f' % p))


if __name__ == '__main__':
    main()
