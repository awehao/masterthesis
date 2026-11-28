#!/usr/bin/env python3
"""住宅任務有無預測對照（run_house_pred.sh）彙整：house_pred_summary.py [--json out.json]
逐趟用 第八次進度報告素材/產生程式/seed_batch_analyze.analyze（判定 OK／失敗、任務時間、各段時間、離行人最近距離、靠近時間、會車事件）；
A＝有預測（原樣）、B＝NAV_ZERO_OBS_VEL=1。成對（同 CYL_SEED）比較任務時間、離行人最近距離、0.5 m（walk_close）內時間。"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(WS, '第八次進度報告素材', '產生程式'))
import seed_batch_analyze as SA                                       # noqa: E402

KEYS = ('verdict', 'mission_s', 'walk_dmin', 'walk_near_s', 'walk_close_s', 'ys_n', 'still_s', 'reverse_s')


def main():
    rows = []
    for r in csv.reader(open(os.path.join(HERE, 'results', 'house_pred', 'runs.csv'))):
        n, c, s = int(r[0]), r[1], int(r[2])
        try:
            a = SA.analyze(n)
        except Exception as e:                                        # noqa: BLE001
            a = dict(verdict=f'分析失敗 {e!r}'[:60])
        rows.append(dict(run=n, cond=c, seed=s, **{k: a.get(k) for k in KEYS}, seg_s=a.get('seg_s')))
    print('趟  配置 種子 判定  任務s  離行人最近m  靠近s  貼近s  會車事件')
    for r in rows:
        print(r['run'], r['cond'], r['seed'], r['verdict'], r['mission_s'], r['walk_dmin'], r['walk_near_s'], r['walk_close_s'], r['ys_n'])
    out = dict(runs=rows)
    for c in ('A', 'B'):
        x = [r for r in rows if r['cond'] == c]
        ok = [r for r in x if r['verdict'] == 'OK']
        out[c] = dict(n=len(x), ok=len(ok), mission_mean=round(float(np.mean([r['mission_s'] for r in ok])), 1) if ok else None,
                      dmin_mean=round(float(np.mean([r['walk_dmin'] for r in x if r['walk_dmin'] is not None])), 3) if x else None,
                      close_mean=round(float(np.mean([r['walk_close_s'] for r in x if r['walk_close_s'] is not None])), 1) if x else None)
    seeds = sorted({r['seed'] for r in rows})
    pa = []
    for s in seeds:
        a_ = [r for r in rows if r['seed'] == s and r['cond'] == 'A' and r['verdict'] == 'OK']
        b_ = [r for r in rows if r['seed'] == s and r['cond'] == 'B' and r['verdict'] == 'OK']
        if a_ and b_:
            pa.append(dict(seed=s, d_mission=round(b_[0]['mission_s'] - a_[0]['mission_s'], 1), d_dmin=round(b_[0]['walk_dmin'] - a_[0]['walk_dmin'], 3),
                           d_close=round(b_[0]['walk_close_s'] - a_[0]['walk_close_s'], 1)))
    out['paired_B_minus_A'] = pa
    print('A', out['A']); print('B', out['B']); print('成對 B−A', pa)
    if '--json' in sys.argv:
        json.dump(out, open(sys.argv[sys.argv.index('--json') + 1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
