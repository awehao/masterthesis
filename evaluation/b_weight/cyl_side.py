#!/usr/bin/env python3
"""夾圓柱：手指開始跨過圓柱到閉爪之間，手偏左右多少（12/26；第 380 趟手還沒到就把圓柱推倒）。用法：cyl_side.sh <趟,趟…>
偏差取開合方向（指尖座標裡水平的那一軸）；手指張開 8.9 mm、夾住圓柱時 3.9 mm ⇒ 左右各約 5 mm 空隙。圓柱用倒下前的真值位置。"""
import json
import os
import sys

import numpy as np

E = '/home/howardchen/masterthesis/evaluation'
sys.path[:0] = [E + '/motm_b', E]
os.chdir(E)
import door_drawer_ctrl as DC                                         # noqa: E402

K = DC.P.K


def run(N):
    D = E + '/runs/m8house_d2_unified_%d/' % N
    ev = json.load(open(D + 'd2_d2w.json'))['events']; L = np.load(D + 'log.npz')['L']; r = json.load(open(D + 'result.json'))
    c0 = np.r_[np.asarray(r['cyl']['xy0'], float), 0.55]
    ts = [e['t'] for e in ev if e['what'] == 'pick_start'][0]; tc = [e['t'] for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'CLOSE' and e['t'] > ts][0]
    A = np.array([[float(x) if x is not None else np.nan for x in w] for w in r['cyl']['log']]); m = (A[:, 0] > ts) & (A[:, 0] < tc + 0.3)
    mv = A[m][np.hypot(A[m][:, 1] - c0[0], A[m][:, 2] - c0[1]) > 0.002]; tk = mv[0, 0] if len(mv) else None      # 閉爪前圓柱被碰動（>2 mm）的時刻
    out = []
    for w in L[(L[:, 0] >= tc - 4.0) & (L[:, 0] <= tc)][::2]:
        T = K.fk(w[1:10], 'link_tcp'); d = c0 - T[:3, 3]; a = T[:3, 2]
        ax = min((0, 1), key=lambda j: abs(T[2, j])); fa = T[:3, ax]      # 兩個側向軸裡比較水平的那個＝開合方向
        v = np.hypot(*(L[min(np.searchsorted(L[:, 0], w[0] + .05), len(L) - 1), 1:3] - w[1:3])) / .05
        out.append((w[0] - tc, 1000 * d @ a, 1000 * d @ fa, 1000 * (T[2, 3] - c0[2]), v))
    Z = np.array(out); k = np.nonzero(Z[:, 1] < 30.0)[0]
    if not len(k):
        return dict(run=N, note='沒靠近', knock=tk)
    S = Z[k[0]:]; i = int(np.abs(S[:, 2]).argmax())
    return dict(run=N, first=S[0], worst=S[i], end=S[-1], knock=None if tk is None else tk - tc)


if __name__ == '__main__':
    print('| 趟 | 手指剛到圓柱前（離中心 30 mm）偏左右 mm | 之後最大 mm | 閉爪時 mm | 當時車速 m/s | 閉爪前圓柱被碰動 |\n|---|---|---|---|---|---|')
    for n in map(int, sys.argv[1].split(',')):
        try:
            o = run(n)
        except Exception as x:                                        # noqa: BLE001
            print('| %d | 讀不到 %r |' % (n, x)); continue
        if 'first' not in o:
            print('| %d | %s | | | | %s |' % (n, o['note'], o['knock'])); continue
        print('| %d | %+.1f | %+.1f | %+.1f | %.2f | %s |' % (n, o['first'][2], o['worst'][2], o['end'][2], o['first'][4], '沒有' if o['knock'] is None else '閉爪前 %.1f s' % -o['knock']))
