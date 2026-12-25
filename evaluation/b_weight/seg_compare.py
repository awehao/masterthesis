#!/usr/bin/env python3
"""完整任務替身：同一段落比平順（12/25）。用法：seg_compare.py [--to pen|cyl|door|closed] TAG...
每趟列：該段時間、底盤急動、手臂急動、左右反轉次數（車身座標側向速度，平滑後超過 ±2 cm/s 才算）、離人最近。"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mission_score as MS                                            # noqa: E402

D = os.path.join(os.path.dirname(HERE), 'results', 'motm_direct', 'd2')


def flips(v, thr=0.02):
    s, n = 0, 0
    for x in v:
        if abs(x) > thr:
            z = 1 if x > 0 else -1
            n += s != 0 and z != s
            s = z
    return n


def main():
    a = sys.argv[1:]
    to = 'pen'
    if a and a[0] == '--to':
        to, a = a[1], a[2:]
    for tag in a:
        R = np.load(os.path.join(D, tag + '_stub.npz'))['rows']
        ev = json.load(open(os.path.join(D, tag + '_d2w.json')))['events']
        f = lambda w, k=0: ([e['t'] for e in ev if e['what'] == w] + [None] * 9)[k]   # noqa: E731
        M = [('起點→抓到門把', f('d2_takeover'), f('bind_committed')), ('開門→圓柱放盒', f('bind_committed'), f('pick_binned')), ('抽屜→筆放盒', f('pick_binned'), f('pick_binned', 1)),
             ('關抽屜', f('pick_binned', 1), f('pick_dr_closed')), ('回程關門', f('pick_dr_closed'), f('pick_door_closed'))]
        end = dict(door=1, cyl=2, pen=3, closed=5)[to]
        print('==', tag)
        for nm, t0, t1 in M[:end] + [('合計', M[0][1], M[end - 1][2])]:
            if t0 is None or t1 is None:
                print('   %-10s 沒走到' % nm)
                continue
            r = R[(R[:, 0] >= t0) & (R[:, 0] <= t1)]
            s = MS._smooth(r)
            k = np.ones(25) / 25
            print('   %-10s %6.1f s｜底盤急動 %.2f｜手臂急動 %.2f｜左右反轉 %d 次' % (nm, t1 - t0, s['jerk_base_rms'], s['jerk_arm_rms'], flips(np.convolve(r[:, 12], k, 'same'))))


if __name__ == '__main__':
    main()
