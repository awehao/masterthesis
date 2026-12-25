#!/usr/bin/env python3
"""Isaac 完整任務：每一趟夾圓柱、抓抽屜把手那一刻，手（實際關節角度算的）離抓取點多遠（12/26；手臂模型各部分的閉迴路比較，補論文 4.2.3 寫的「仍需閉迴路比較」）。
用法：arm_isaac.sh <isaac.jsonl>[,<…>] [組,組,…]"""
import json
import os
import sys

import numpy as np

E = '/home/howardchen/masterthesis/evaluation'
sys.path[:0] = [E + '/motm_b', E]
os.chdir(E)
import door_drawer_ctrl as DC                                         # noqa: E402

K = DC.P.K
NM = dict(O='原本（全部都有）', OD='直接積分（慢半拍、下垂都不知道）', OS='不補下垂', OL='不知道慢半拍', OA='不慢慢修手的目標', C16='新版（全部都有）', C16D='新版，慢半拍、下垂都不知道')


def at(L, te, Tg, n=None):
    Z = L[(L[:, 0] >= te - 0.12) & (L[:, 0] <= te)]
    d = np.array([K.fk(r[1:10], 'link_tcp')[:3, 3] - Tg for r in Z]).mean(0) * 1000
    if n is None:
        return dict(d=float(np.linalg.norm(d)), z=float(d[2]))
    sd = np.array([-n[1], n[0], 0.0])
    return dict(along=float(d @ n), side=float(d @ sd), z=float(d[2]), d=float(np.linalg.norm(d)))


def run(N):
    D = E + '/runs/m8house_d2_unified_%d/' % N
    ev = json.load(open(D + 'd2_d2w.json'))['events']; L = np.load(D + 'log.npz')['L']; o = {}
    close = [e['t'] for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'CLOSE']
    cy = [e for e in ev if e['what'] == 'pick_start']; dr = [e for e in ev if e['what'] == 'pick_dr_start']
    td = dr[0]['t'] if dr else 1e9
    if cy and cy[0]['t'] < td - 1:
        Tg = [e for e in ev if e['what'] in ('pick_start', 'pick_goal', 'pick_target') and 'T_grasp' in e and e['t'] < td - 1][-1]['T_grasp'][:3]
        c = [t for t in close if cy[0]['t'] < t < td - 1]
        o['cyl'] = dict(at(L, c[0], np.array(Tg)), ok=True) if c else dict(ok=False)
    if dr:
        s = dr[0]; n = np.array([s['pull'][0], s['pull'][1], 0.0]); c = [t for t in close if t > td]; te = c[0] if c else L[-1, 0]
        o['dr'] = dict(at(L, te, np.array(s['T_grasp'][:3]), n), ok=bool(c), force=float(L[-1, 34]) if not c else None)
        o['pull'] = any(e['what'] == 'pick_phase' and e.get('phase') == 'PULL' and e['t'] > td for e in ev)
    return o


if __name__ == '__main__':
    R = [json.loads(x) for f in sys.argv[1].split(',') for x in open(f)]
    G = sys.argv[2].split(',') if len(sys.argv) > 2 else ['O', 'OD', 'OS', 'OA', 'C16', 'C16D']
    print('| 設定 | 種子 | 趟 | 整趟 | 夾圓柱：手差 mm（上下） | 抓抽屜把手：手差 mm（上下） | 說明 |\n|---|---|---|---|---|---|---|')
    S = {}
    for g in G:
        for r in sorted((r for r in R if r['group'] == g), key=lambda r: r['seed']):
            try:
                o = run(r['run'])
            except Exception as x:                                    # noqa: BLE001
                print('| %s | %d | %d | %s | 讀不到 %r | | |' % (NM.get(g, g), r['seed'], r['run'], r.get('verdict'), x)); continue
            f = lambda k: '—' if k not in o else ('沒閉爪' if not o[k]['ok'] and k == 'cyl' else '%.1f（%+.1f）' % (o[k]['d'], o[k]['z']))   # noqa: E731
            note = '' if 'dr' not in o or o['dr']['ok'] else '沒閉爪；離把手還有 %.0f mm，手指受力 %.0f N' % (o['dr']['along'], o['dr']['force'])
            print('| %s | %d | %d | %s | %s | %s | %s |' % (NM.get(g, g), r['seed'], r['run'], '成功 %.0f s' % r['mission_s'] if r['verdict'] == 'OK' and r.get('mission_s') else r['verdict'], f('cyl'), f('dr'), note))
            S.setdefault(g, []).append((r['verdict'] == 'OK', o.get('pull', False), o.get('dr', {}).get('z')))
    print('\n| 設定 | 整趟成功 | 抓住抽屜把手 | 抓把手前手的上下差 mm |\n|---|---|---|---|')
    for g, v in S.items():
        z = [x[2] for x in v if x[2] is not None]
        print('| %s | %d/%d | %d/%d | %s |' % (NM.get(g, g), sum(x[0] for x in v), len(v), sum(x[1] for x in v), len(v), '、'.join('%+.1f' % x for x in z) or '—'))
