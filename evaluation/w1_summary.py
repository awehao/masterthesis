#!/usr/bin/env python3
"""W1（從完整住宅任務切段）彙整：w1_summary.py [--json out.json] [--png out.png]
逐趟：第八次進度報告素材/產生程式/seed_batch_analyze.analyze（判定、marks、各段時間 seg_s、底盤靜止中動手臂／邊走邊動手臂）。
操作段（marks 事件差；起始事件沒出現 ⇒「未嘗試」，不算失敗也不算成功）：
  開門（takeover→pass_start）、圓柱取放收納（pass_start→cyl_binned）、開抽屜＋取筆收納（→pen_binned）、關抽屜（→dr_closed）、回程開關門（→door_closed）。
比較：同空間、同種子 M（移動中操作）vs S（嚴格停車操作）各段時間（兩者都完成的種子，Wilcoxon）與完成率。"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(WS, '第八次進度報告素材', '產生程式'))
import seed_batch_analyze as SA                                       # noqa: E402

OPS = [('takeover', 'pass_start', '開門'), ('pass_start', 'cyl_binned', '圓柱取放收納'), ('cyl_binned', 'pen_binned', '開抽屜＋取筆收納'),
       ('pen_binned', 'dr_closed', '關抽屜'), ('dr_closed', 'door_closed', '回程開關門')]   # (起始事件, 完成事件, 名稱)：段時間＝完成 − 起始（seed_batch_analyze marks）


def load():
    rows = []
    for r in csv.reader(open(os.path.join(HERE, 'results', 'w1', 'runs.csv'))):
        n, st, sp, k = int(r[0]), r[1], r[2], int(r[3])
        try:
            a = SA.analyze(n)
        except Exception as e:                                        # noqa: BLE001
            a = dict(verdict=f'分析失敗 {e!r}'[:60], marks={}, seg_s={})
        m = {k: v for k, v in (a.get('marks') or {}).items() if v is not None}
        ops = {}
        for ev0, ev1, lab in OPS:
            if ev0 not in m:
                ops[lab] = dict(state='未嘗試')
            elif ev1 in m:
                ops[lab] = dict(state='完成', t=round(float(m[ev1]) - float(m[ev0]), 2))
            else:
                ops[lab] = dict(state='失敗')
        rows.append(dict(run=n, strategy=st, space=sp, seed=k, verdict=a.get('verdict'), mission_s=a.get('mission_s'),
                         still_arm_s=a.get('still_arm_s'), moving_arm_s=a.get('moving_arm_s'), ops=ops))
    return rows


def summarize(rows):
    from scipy.stats import wilcoxon
    S = {}
    for sp in ('N', 'C'):
        for st in ('M', 'S'):
            x = [r for r in rows if r['space'] == sp and r['strategy'] == st]
            S[f'{sp}|{st}'] = dict(n=len(x), mission_ok=sum(r['verdict'] == 'OK' for r in x),
                                   mission_mean=round(float(np.mean([r['mission_s'] for r in x if r['verdict'] == 'OK'])), 1) if any(r['verdict'] == 'OK' for r in x) else None,
                                   ops={lab: dict(done=sum(r['ops'][lab]['state'] == '完成' for r in x), fail=sum(r['ops'][lab]['state'] == '失敗' for r in x),
                                                  na=sum(r['ops'][lab]['state'] == '未嘗試' for r in x),
                                                  t_mean=round(float(np.mean([r['ops'][lab]['t'] for r in x if r['ops'][lab]['state'] == '完成' and r['ops'][lab].get('t') is not None])), 1)
                                                  if any(r['ops'][lab]['state'] == '完成' and r['ops'][lab].get('t') is not None for r in x) else None) for _, _, lab in OPS})
        for _, _, lab in OPS:                                         # 成對：同種子 M − S
            d = []
            for k in sorted({r['seed'] for r in rows if r['space'] == sp}):
                a_ = [r for r in rows if r['space'] == sp and r['seed'] == k and r['strategy'] == 'M' and r['ops'][lab]['state'] == '完成']
                b_ = [r for r in rows if r['space'] == sp and r['seed'] == k and r['strategy'] == 'S' and r['ops'][lab]['state'] == '完成']
                if a_ and b_ and a_[0]['ops'][lab].get('t') is not None and b_[0]['ops'][lab].get('t') is not None:
                    d.append(a_[0]['ops'][lab]['t'] - b_[0]['ops'][lab]['t'])
            o = dict(n=len(d))
            if d:
                o.update(mean=round(float(np.mean(d)), 1), median=round(float(np.median(d)), 1))
                if len(d) >= 6 and any(abs(v) > 1e-9 for v in d):
                    o['wilcoxon_p'] = round(float(wilcoxon(d).pvalue), 4)
            S[f'paired|{sp}|{lab}|M_minus_S'] = o
    return S


def main():
    rows = load()
    for r in rows:
        print(r['run'], r['strategy'], r['space'], r['seed'], r['verdict'], r['mission_s'], {k: (v['state'] + (f" {v['t']}" if v.get('t') else '')) for k, v in r['ops'].items()})
    S = summarize(rows)
    for k, v in S.items():
        print(k, v)
    if '--json' in sys.argv:
        json.dump(dict(runs=rows, summary=S), open(sys.argv[sys.argv.index('--json') + 1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
