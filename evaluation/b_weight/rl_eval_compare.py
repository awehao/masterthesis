#!/usr/bin/env python3
"""後續研究 B（12/17）：RL 評估趟 vs 兩組基準（F＝最佳固定權重＋原速度、vmax＝F＋永遠最快），同一情境、同一個 J。
基準趟來自 scenario_panel_speed_1（茶几 ct、邊桌 A ea、邊桌 B eb、茶几＋行人 p1）；J 基準＝F 成功趟平均（同速度檢查）。
用法：python3 rl_eval_compare.py <rl 資料夾> [--json 輸出]"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import search_fixed as SF                                             # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
PANEL = os.path.join(ROOT, '後續研究', 'B_學習式權重', 'scenario_panel_speed_1', 'runs.jsonl')
CF = dict(lam_s=0.3, lam_e=0.2, fail=3.0, d_safe=0.30, pen_safe=0.5, pen_rt=0.2)   # 同 scenario_panel


def ctx_key(c):
    """評估情境 → 速度檢查的情境代號。"""
    f = c.get('CYL_FURN')
    if f == 'end_table_a':
        return 'ea'
    if f == 'end_table_b':
        return 'eb'
    if str(c.get('D2_WALKERS')) == '0':
        return 'ct'
    if str(c.get('D2_WALKER_T0')) in ('39', '39.0'):
        return 'p1'
    return None


def main():
    d = sys.argv[1]
    base = {}
    for l in open(PANEL):
        r = json.loads(l)
        base.setdefault((r['s'], r['k']), []).append(r['res'])
    refs = {}
    for s in ('ct', 'ea', 'eb', 'p1'):
        oks = [x for x in base.get((s, 'F'), []) if x.get('ok')]
        refs[s] = dict(T_seg=np.mean([x['T_seg'] for x in oks]), jerk_base_rms=np.mean([x['jerk_base_rms'] for x in oks]),
                       jerk_arm_rms=np.mean([x['jerk_arm_rms'] for x in oks]), close_ep_mm=np.mean([x['close_ep_mm'] for x in oks if x.get('close_ep_mm')] or [1.0]))
    J = lambda x, s: SF.cost([x], [refs[s]], CF)                     # noqa: E731
    out = dict(baseline={}, rl=[])
    for s in refs:
        for k in ('F', 'vmax'):
            xs = base.get((s, k), [])
            if xs:
                js = [J(x, s) for x in xs]
                out['baseline']['%s_%s' % (s, k)] = dict(J=round(float(np.mean([j[0] for j in js])), 4), T=[x.get('T_seg') for x in xs],
                                                          s=[j[1][0].get('s') for j in js], n=len(xs), n_ok=sum(1 for x in xs if x.get('ok')))
    for l in open(os.path.join(d, 'episodes.jsonl')):
        r = json.loads(l)
        if r['kind'] != 'eval':
            continue
        s = ctx_key(r['ctx'])
        sp = os.path.join(d, 'scores', r['tag'].rstrip('r') + '.json')
        if s is None or not os.path.exists(sp):
            continue
        x = json.load(open(sp))
        j, p = J(x, s)
        out['rl'].append(dict(k=r['k'], ctx=s, ok=x.get('ok'), T=x.get('T_seg'), J=round(float(j), 4), t=p[0].get('t'), s=p[0].get('s'), e=p[0].get('e'),
                              pol=(r.get('train') or {}).get('version')))
    print('基準（J：F＝1.5）')
    for k, v in out['baseline'].items():
        print('  %-8s J=%-6s T=%s s=%s ok=%d/%d' % (k, v['J'], v['T'], [None if a is None else round(a, 2) for a in v['s']], v['n_ok'], v['n']))
    print('RL 評估')
    for r in out['rl']:
        print('  e%04d %-3s ok=%-5s T=%-6s J=%-6s t=%s s=%s e=%s' % (r['k'], r['ctx'], r['ok'], r['T'], r['J'], r['t'], r['s'], r['e']))
    if '--json' in sys.argv:
        json.dump(out, open(sys.argv[sys.argv.index('--json') + 1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
