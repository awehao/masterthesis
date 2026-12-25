#!/usr/bin/env python3
"""Isaac 批次逐步比較（12/26）：每次閉爪時手差多少、從下指令到閉爪花多久、離環境最近多少，依組別列出。
用法：isaac_steps.py <isaac.jsonl>[,第二個檔] [基準組，預設 C16]   只算成功趟；差值用同一種子配對。
--all：失敗的趟也算到它做完的那幾步（另外列出失敗原因）；整趟的項目（離環境最近、開門）只算成功趟。
給「手臂模型關」（C16D）、「手臂動作時全身避碰關」（C16F）兩個對照用。"""
import json
import os
import sys

import numpy as np

RUNS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'runs')
NAMES = ('圓柱', '抽屜把手', '筆', '抽屜把手（關）', '門把（關）')


def steps(n):
    d = json.load(open(os.path.join(RUNS, 'm8house_d2_unified_%d' % n, 'd2_d2w.json')))
    ev, o, task, t0 = d['events'], {}, None, None
    k = {'drawer': '抽屜把手', 'marker': '筆', 'dr_close': '抽屜把手（關）', 'door_close': '門把（關）'}
    for e in ev:
        if e['what'] == 'pick_app':
            kd = (e.get('app') or {}).get('kind')
            if kd in ('observe', 'dr_close_vis', 'dr_hold'):
                continue
            task, t0 = k.get(kd, '圓柱' if kd is None else kd), e['t']
        elif e['what'] == 'pick_phase' and e.get('phase') == 'CLOSE' and task:
            o.setdefault(task, dict(ep=e.get('ep_mm'), er=e.get('er_deg'), T=e['t'] - t0))
    m = d.get('meas_clear_min') or {}
    o['_env'], o['_self'], o['_shell'] = (None if m.get(x) is None else 1000 * m[x] for x in ('env', 'self', 'shell_bar'))
    o['_open'] = next((e['t'] for e in ev if e['what'] == 'release_committed'), np.nan) - next((e['t'] for e in ev if e['what'] == 'bind_committed'), np.nan)
    pu = [e for e in ev if e['what'] == 'pick_dr_pulled']
    o['_pull'] = pu[0].get('err_mm') if pu else None
    return o


def main():
    arg, every = [x for x in sys.argv[1:] if x != '--all'], '--all' in sys.argv
    R = [dict(json.loads(x), seed='%d-%d' % (i, json.loads(x)['seed'])) for i, f in enumerate(arg[0].split(',')) for x in open(f)]
    base = arg[1] if len(arg) > 1 else 'C16'
    G, bad = {}, {}
    for r in R:
        ok = str(r.get('verdict', '')).startswith('OK')
        if not ok:
            bad.setdefault(r['group'], []).append('種子 %s（第 %s 趟）%s' % (r['seed'].split('-')[1], r['run'], r.get('verdict')))
        if ok or every:
            try:
                st = steps(r['run'])
                if not ok:
                    st.update(_env=None, _self=None, _shell=None, _open=np.nan)
                G.setdefault(r['group'], {}).setdefault(r['seed'], st)
            except Exception as e:                                    # noqa: BLE001
                print('讀不到', r['run'], repr(e)[:80])
    gs = sorted(G, key=lambda g: (g != 'O', g != base, g))
    n_ = {g: sum(1 for r in R if r['group'] == g) for g in gs}
    print('成功／跑過：', '，'.join('%s %d／%d' % (g, n_[g] - len(bad.get(g, [])), n_[g]) for g in gs))
    for g, b in bad.items():
        print('  %s 失敗：%s' % (g, '；'.join(b)))

    def row(name, f, d=2):
        c = []
        for g in gs:
            v = [x for x in (f(s) for s in G[g].values()) if x is not None and np.isfinite(x)]
            c.append('%.*f／%.*f' % (d, np.mean(v), d, max(v)) if v else '—')
        for g in gs:
            if g == base or base not in G:
                continue
            q = [(f(G[g][s]), f(G[base][s])) for s in G[g] if s in G[base]]
            q = np.array([a - b for a, b in q if a is not None and b is not None and np.isfinite(a) and np.isfinite(b)])
            c.append('%+.*f（%d/%d 較大）' % (d, q.mean(), (q > 0).sum(), len(q)) if len(q) else '—')
        print('| %s | %s |' % (name, ' | '.join(c)))
    hd = gs + ['%s−%s 同種子' % (g, base) for g in gs if g != base and base in G]
    print('\n每格：平均／最大\n| | %s |\n|%s' % (' | '.join(hd), '---|' * (len(hd) + 1)))
    for n in NAMES:
        row('閉爪時手差 mm：' + n, lambda s: (s.get(n) or {}).get('ep'))
    for n in NAMES:
        row('下指令到閉爪 s：' + n, lambda s: (s.get(n) or {}).get('T'), 1)
    row('拉開抽屜誤差 mm', lambda s: s['_pull'])
    row('開門 s', lambda s: s['_open'], 1)
    print('\n離得最近（每格：平均／最小）')
    for n, k in (('手臂離環境 mm', '_env'), ('手臂離自己 mm', '_self'), ('夾爪殼離把手 mm', '_shell')):
        print('| %s | %s |' % (n, ' | '.join('%.1f／%.1f' % (np.mean(v), min(v)) if (v := [s[k] for s in G[g].values() if s[k] is not None]) else '—' for g in gs)))


if __name__ == '__main__':
    main()
