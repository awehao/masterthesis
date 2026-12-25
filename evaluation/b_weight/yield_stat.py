#!/usr/bin/env python3
"""完整任務每趟的會車層動作：會車段數、換選擇次數、換邊次數、每段多久（原會車層 yield_pred 與 yield_topo 都可）。yield_stat.py TAG..."""
import json
import os
import sys

import numpy as np

D = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'results', 'motm_direct', 'd2')
for tag in sys.argv[1:]:
    w = json.load(open(os.path.join(D, tag + '_d2w.json')))
    E = [e for e in w['events'] + [x for x in w.get('ctrl_events', []) if isinstance(x, dict)] if str(e.get('what')).startswith(('yield_pred', 'yield_topo')) and 't_ys' in e]
    E = [e for _, e in sorted({(e['t_ys'], e['what']): e for e in E}.items())]
    ep, cur = [], []
    for e in E:
        if cur and e['t_ys'] - cur[-1]['t_ys'] > 6:
            ep.append(cur)
            cur = []
        cur.append(e)
        if e['what'].endswith('_release'):
            ep.append(cur)
            cur = []
    if cur:
        ep.append(cur)
    o, n = [], 0
    for c in ep:
        s = [e.get('side') if e['what'] == 'yield_pred' else e.get('cls') for e in c if not e['what'].endswith('_release')]
        n += max(0, len(s) - 1)
        o.append(f"{c[0]['t_ys']:.0f}–{c[-1]['t_ys']:.0f}s 換{max(0, len(s) - 1)}(邊{sum(a != b for a, b in zip(s[:-1], s[1:]))})")
    print(tag, '會車段', len(ep), '總換選擇', n, '總時間 %.1f s' % sum(c[-1]['t_ys'] - c[0]['t_ys'] for c in ep), '|', '；'.join(o))
