#!/usr/bin/env python3
"""E0 住宅完整任務彙整：e0_summary.py [--json out.json] [--missing]
runs.csv 每列：N,策略(M/S/H),格局(A/B),交通(W 有行人／N 無行人),種子。格局 A 無行人的 M／S 沿用 W1 一般空間（同條件：r2w3、D2_WALKERS=0、CYL_SEED 1–10）。
比較：每格（策略×格局×交通×種子）取首次完整成功（同 W1，Howard 11/28「只比成功趟」）；失敗格同設定重跑（--missing，上限 6）。"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import w1_summary as W1                                              # noqa: E402

R = os.path.join(HERE, 'results', 'e0')


def load(with_w1=True):
    rows = []
    if with_w1:                                                       # 格局 A 無行人 ⇐ W1 一般空間
        for r in W1.load():
            if r['space'] == 'N':
                rows.append(dict(r, layout='A', traffic='N', src='w1'))
    p = os.path.join(R, 'runs.csv')
    if os.path.exists(p):
        for x in csv.reader(open(p)):
            r = W1.load_one(int(x[0]), x[1], 'N', int(x[4]))
            rows.append(dict(r, layout=x[2], traffic=x[3], src='e0'))
    return rows


def pick_ok(rows):
    att, ok = {}, {}
    for r in sorted(rows, key=lambda r: r['run']):
        c = (r['strategy'], r['layout'], r['traffic'], r['seed'])
        att[c] = att.get(c, 0) + 1
        if r['verdict'] == 'OK' and c not in ok:
            ok[c] = r
    return ok, att


def summarize(rows):
    from scipy.stats import wilcoxon
    ok, att = pick_ok(rows)
    S = dict(attempts=dict(total=len(rows), ok_cells=len(ok), cells=len(att)))
    for lay in ('A', 'B'):
        for tr in ('N', 'W'):
            for st in ('M', 'S', 'H'):
                x = [r for c, r in ok.items() if c[:3] == (st, lay, tr)]
                if x or any(c[:3] == (st, lay, tr) for c in att):
                    S[f'{lay}|{tr}|{st}'] = dict(n_ok=len(x), attempts=sum(n for c, n in att.items() if c[:3] == (st, lay, tr)),
                                                 mission_mean=round(float(np.mean([r['mission_s'] for r in x])), 1) if x else None,
                                                 ops={o[2]: (round(float(np.mean(v)), 1) if v else None) for o in W1.OPS
                                                      for v in [[r['ops'][o[2]]['t'] for r in x if r['ops'][o[2]].get('t') is not None]]})
            d = [ok[('M', lay, tr, k)]['mission_s'] - ok[('S', lay, tr, k)]['mission_s'] for k in range(1, 11)
                 if ('M', lay, tr, k) in ok and ('S', lay, tr, k) in ok]
            if d:
                o = dict(n=len(d), mean=round(float(np.mean(d)), 1), median=round(float(np.median(d)), 1))
                if len(d) >= 6:
                    o['wilcoxon_p'] = round(float(wilcoxon(d).pvalue), 4)
                S[f'paired|{lay}|{tr}|M_minus_S'] = o
    return S


def registry(rows):
    """E0 成功格（src=e0）寫入 plan1127/registry.csv；鍵同規劃清單：E0/E/<house_A|house_B_heldout>/<scripted_walkers|no_walkers>/seed<KK>/<方法>。"""
    import time
    reg = os.path.join(HERE, 'results', 'plan1127', 'registry.csv')
    have = {r['run_key'] for r in csv.DictReader(open(reg))}
    meth = dict(M='wb_mpc_full', S='stop_before_approach_wb_mpc', H='holistic_qp_adapted')
    ok, _ = pick_ok(rows)
    new = []
    for (st, lay, tr, k), r in sorted(ok.items()):
        if r['src'] != 'e0':
            continue
        key = f"E0/E/{'house_A' if lay == 'A' else 'house_B_heldout'}/{'scripted_walkers' if tr == 'W' else 'no_walkers'}/seed{k:02d}/{meth[st]}"
        if key not in have:
            have.add(key)
            new.append([key, 'done', 'e0', os.path.join('evaluation', 'runs', f"m8house_d2_unified_{r['run']}", 'result.json'), time.strftime('%F_%T')])
    with open(reg, 'a', newline='') as f:
        csv.writer(f).writerows(new)
    print('E0 registry 新增', len(new))


def missing(rows, max_att=6):
    ok, att = pick_ok(rows)
    for c in sorted(att):
        if c not in ok and att[c] < max_att:
            print(*c, att[c])


def main():
    rows = load()
    if '--registry' in sys.argv:
        registry(rows)
        return
    if '--missing' in sys.argv:
        missing([r for r in rows if r['src'] == 'e0'])
        return
    S = summarize(rows)
    for k, v in S.items():
        print(k, v)
    if '--json' in sys.argv:
        json.dump(dict(runs=rows, summary=S), open(sys.argv[sys.argv.index('--json') + 1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
