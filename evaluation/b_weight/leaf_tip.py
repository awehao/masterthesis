#!/usr/bin/env python3
"""Isaac 每趟「回程繞過打開的門」：底盤邊緣離門扇（依當時真實門角轉過去的方盒）最近多少、那時多快、門開幾度。唯讀。
用法：leaf_tip.py <isaac.jsonl>[,<第二份>] [組…]"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, os.path.dirname(HERE))
import door_wbopt as W                                                # noqa: E402
RB = float(W.DOC.RB); leaf = W._static()[1]


def near(x, y, phi):
    a = -phi; ca, sa = np.cos(a), np.sin(a); hx, hy = float(leaf[3][0]), float(leaf[3][1])
    cx, cy = ca * leaf[1][0] - sa * leaf[1][1], sa * leaf[1][0] + ca * leaf[1][1]
    lx, ly = ca * (x - cx) + sa * (y - cy), -sa * (x - cx) + ca * (y - cy)
    return np.hypot(lx - np.clip(lx, -hx, hx), ly - np.clip(ly, -hy, hy)) - RB


if __name__ == '__main__':
    G = sys.argv[2:] or ['O', 'C16']; out = {}
    for f in sys.argv[1].split(','):
        for l in open(f):
            r = json.loads(l)
            if r['group'] not in G:
                continue
            D = os.path.join(ROOT, 'evaluation/runs/m8house_d2_unified_%d/' % r['run'])
            try:
                ev = json.load(open(D + 'd2_d2w.json'))['events']; L = np.load(D + 'log.npz')['L']
            except Exception:
                continue
            t0 = r['marks'].get('dr_closed') or 0
            if not t0:
                continue
            s = [x['t'] for x in ev if x['what'] in ('door_close_seek', 'pick_door_close_start', 'door_close_turn_first')]
            te = r['marks'].get('door_closed') or r['t_end']; te2 = min([x for x in s if x > t0] or [te])
            m = (L[:, 0] > t0) & (L[:, 0] < te2); d = near(L[m, 1], L[m, 2], L[m, 43])
            if not len(d):
                continue
            i = int(np.argmin(d)); T = L[m]; j = max(i - 20, 0); v = np.hypot(T[i, 1] - T[j, 1], T[i, 2] - T[j, 2]) / max(T[i, 0] - T[j, 0], 1e-6)
            out.setdefault((r['group'], os.path.basename(os.path.dirname(f))), []).append((r['seed'], r['run'], r['verdict'] == 'OK', round(100 * float(d[i]), 1), round(float(T[i, 0]), 1), round(float(v), 2), round(math.degrees(float(T[i, 43])), 1), round(float(T[i, 1]), 2), round(float(T[i, 2]), 2)))
    for k in sorted(out):
        v = out[k]; print(k, '趟', len(v), '離門扇最近 cm：中位 %.1f、最小 %.1f' % (np.median([x[3] for x in v]), min(x[3] for x in v)))
        for x in sorted(v, key=lambda x: x[3])[:7]:
            print('   種子 %d 第 %d 趟 %s 最近 %.1f cm（t=%.1f，%.2f m/s，門 %.1f°，車 %.2f, %.2f）' % (x[0], x[1], '成功' if x[2] else '失敗', *x[3:]))
