#!/usr/bin/env python3
"""每次抓取從開始伸手到閉爪花幾秒、回程關門從交接到門開始轉花幾秒（12/26）。用法：reach_times.py <isaac.jsonl> [組,組…]（預設 O,C16,C17）
時刻取自控制事件：APPROACH 開始 → CLOSE 開始（圓柱沒有 APPROACH 事件，從 pick_start 起算）；回程門：pick_door_close_start → APPROACH → CLOSE → SWING。只列成功趟。"""
import json
import os
import sys

RUNS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'runs')
NAME = ['圓柱', '抽屜把手（開）', '筆', '抽屜把手（關）']


def one(n):
    E = sorted(json.load(open(f'{RUNS}/m8house_d2_unified_{n}/d2_d2w.json'))['events'], key=lambda e: e['t'])
    dc = next((e['t'] for e in E if e['what'] == 'pick_door_close_start'), 1e9)
    out, a = [], next((e['t'] for e in E if e['what'] == 'pick_start'), None)
    for e in E:
        if e['what'] != 'pick_phase' or e['t'] > dc:
            continue
        if e.get('phase') == 'APPROACH':
            a = e['t']
        elif e.get('phase') == 'CLOSE' and a is not None:
            out.append(e['t'] - a); a = None
    ph = lambda p: next((e['t'] for e in E if e['what'] == 'pick_phase' and e.get('phase') == p and e['t'] > dc), None)   # noqa: E731
    d = [None if x is None else x - dc for x in (ph('APPROACH'), ph('CLOSE'), ph('SWING'))]
    return out, d


if __name__ == '__main__':
    R = [json.loads(x) for x in open(sys.argv[1])]
    G = (sys.argv[2] if len(sys.argv) > 2 else 'O,C16,C17').split(',')
    f = lambda x: '—' if x is None else '%.1f' % x                     # noqa: E731
    print('| 組 | 種子 | 趟 | ' + ' | '.join(NAME) + ' | 回程門：交接→伸手 | →閉爪 | →門開始轉 |\n|' + '---|' * 10)
    for g in G:
        for r in sorted((r for r in R if r['group'] == g and r['verdict'] == 'OK'), key=lambda r: r['seed']):
            a, d = one(r['run'])
            print(f"| {g} | {r['seed']} | {r['run']} | " + ' | '.join(f(a[i] if i < len(a) else None) for i in range(4)) + ' | ' + ' | '.join(f(x) for x in d) + ' |')
