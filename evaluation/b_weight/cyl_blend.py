#!/usr/bin/env python3
"""夾圓柱時左右偏的原因（12/26）：開始沿抓取線往前滑的那一刻，「展開→抓取線」的混合做到哪裡。用法：cyl_side.sh 同一套環境；cyl_blend.py <趟,趟…>
混合進度 bp 照 door_pick_ctrl 的公式用紀錄重算：離抓取站位 1.2 m 開始、0.3 m 完成，但每拍最多前進 0.05／_tbmin（_tbmin＝1.875×最大關節位移／0.65 rad/s）。gam＝目標裡「抓取線」佔的比例。"""
import json
import os
import sys

import numpy as np

E = '/home/howardchen/masterthesis/evaluation'
sys.path[:0] = [E + '/motm_b', E, E + '/b_weight']
os.chdir(E)
import door_exit_ctrl as XE                                           # noqa: E402
import cyl_side as CS                                                 # noqa: E402

mj = lambda u: XE.minjerk(min(max(u, 0.0), 1.0))[0]                  # noqa: E731


def run(N):
    D = E + '/runs/m8house_d2_unified_%d/' % N
    ev = json.load(open(D + 'd2_d2w.json'))['events']; L = np.load(D + 'log.npz')['L']; t = L[:, 0]
    ps = [e for e in ev if e['what'] == 'pick_start'][0]; tc = [e['t'] for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'CLOSE' and e['t'] > ps['t']][0]
    jb = [e for e in ev if e['what'] == 'pick_jblend_start' and e['t'] <= tc]; tl = [e['t'] for e in ev if e['what'] == 'pick_line_start' and e['t'] <= tc]
    if not jb or not tl:
        return None
    bg = np.array(ps['base_goal'][:2]); tb = max(3.0, 1.875 * jb[0]['dq_max'] / 0.65); bp = 0.0; T = ps['t']
    while T < tl[0]:
        q = L[np.searchsorted(t, T), 1:3]; pd = min(max((1.2 - float(np.hypot(*(q - bg)))) / 0.9, 0.0), 1.0)
        bp = min(max(pd, bp), bp + 0.05 / tb); T += 0.05
    g = mj((mj(bp) - 0.55) / 0.45); i = np.searchsorted(t, tl[0]); wz = float(L[min(i + 10, len(L) - 1), 3] - L[i - 10, 3]) / 0.2
    s = CS.run(N)
    return dict(run=N, dq=jb[0]['dq_max'], bp=bp, gam=g, lat=float(s['first'][2]) if 'first' in s else None, wz=wz)


if __name__ == '__main__':
    R = []
    for n in map(int, sys.argv[1].split(',')):
        try:
            o = run(n)
        except Exception as x:                                        # noqa: BLE001
            print(n, '讀不到', repr(x)[:60]); continue
        if o is None:
            print(n, '沒有關節內插或沒走到抓取線'); continue
        R.append(o); print('%d 關節要轉 %.2f rad｜開始往前時混合進度 %.2f（抓取線佔 %.0f%%）｜到圓柱前左右偏 %s mm｜車頭 %.2f rad/s' % (n, o['dq'], o['bp'], 100 * o['gam'], None if o['lat'] is None else '%+.1f' % o['lat'], o['wz']))
    R = [r for r in R if r['lat'] is not None]
    if len(R) > 3:
        a = np.array([1 - r['gam'] for r in R]); b = np.abs([r['lat'] for r in R]); w = np.abs([r['wz'] for r in R])
        print('%d 趟；左右偏和「還沒併到線上的比例」相關 %.2f，和車頭轉速相關 %.2f' % (len(R), np.corrcoef(a, b)[0, 1], np.corrcoef(w, b)[0, 1]))
