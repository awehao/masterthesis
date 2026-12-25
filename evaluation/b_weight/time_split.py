#!/usr/bin/env python3
"""完整任務（替身）：整趟的時間花在哪（12/25）。
第一張表：每一段裡「車停著手在動」「車和手都不動」「車在走」各幾秒（幾趟平均）。
第二張表：車在走的時間＝照輪子上限（0.26 m/s）要幾秒＋離牆、家具太近被限速多花幾秒＋其他（行人、起步停車、轉彎）。
用法：cd evaluation; set -a; . ../mission/config/task.env; set +a; /usr/bin/python3 b_weight/time_split.py TAG..."""
import collections
import json
import os
import sys

import numpy as np

E = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [E + '/motm_b', E]
os.environ.setdefault('D2_YIELD_SIDE', '0')
D = E + '/results/motm_direct/d2/'
NM = dict(BIN_MOVE='放進盒子', BIN_REL='放進盒子', BIN_OPEN='放進盒子', BIN_DROP='放進盒子', BIN_STOW='放完收手臂', RETURN='開車', UNFOLD='伸手', APPROACH='伸手', CLOSE='閉爪確認', CONFIRM='閉爪確認', LIFT='提起確認', VERIFY='提起確認',
          PULL='拉／推抽屜', WAIT='等（看筆、算站位）', RETREAT='放開後退開', CARRY='筆提出抽屜', SWING='關門', UNBIND='放開門把', FINGERS='放開門把', BIND='抓住門把')


def split(tag):
    ev = json.load(open(D + tag + '_d2w.json'))['events']
    R = np.load(D + tag + '_stub.npz')['rows'][::5]
    t = R[:, 0]
    k, dt = np.ones(7) / 7, float(np.median(np.diff(t)))
    v = np.r_[np.hypot(*np.diff(R[:, 1:3], axis=0).T) / np.diff(t), 0]
    w = np.r_[np.abs(np.diff(np.unwrap(R[:, 3]))) / np.diff(t), 0]
    qd = np.r_[np.abs(np.diff(R[:, 4:10], axis=0)).max(1) / np.diff(t), 0]
    v, w, qd = (np.convolve(x, k, 'same') for x in (v, w, qd))
    t0 = [e['t'] for e in ev if e['what'] == 'd2_takeover'][0]
    PH = [(t0, '走到門把')]
    for e in ev:
        if e['what'] == 'bind_committed':
            PH.append((e['t'], '開門'))
        elif e['what'] == 'release_committed':
            PH.append((e['t'], '穿門、走到茶几前'))
        elif e['what'] == 'pick_start':
            PH.append((e['t'], '伸手'))
        elif e['what'] == 'pick_phase':
            PH.append((e['t'], NM.get(e.get('phase'), str(e.get('phase')))))
    PH.sort(key=lambda x: x[0])
    T = np.array([p[0] for p in PH])
    ph = np.array([PH[max(np.searchsorted(T, x, 'right') - 1, 0)][1] for x in t])
    m0, st, am = t >= t0, (v < 0.02) & (w < 0.03), qd > 0.05
    out = {p: dt * np.array([(m0 & (ph == p)).sum(), (m0 & (ph == p) & st & am).sum(), (m0 & (ph == p) & st & ~am).sum(), (m0 & (ph == p) & ~st).sum()]) for p in set(ph[m0])}
    return out, R[t >= t0]


def main():
    import door_pass_ctrl as P
    W = P.W
    BX = [(np.asarray(c, float), np.asarray(R, float), np.asarray(h, float)) for _, c, R, h in W._static()[0] if W.base_level(c, R, h)]

    def clr(xy):
        d = np.full(len(xy), 9.0)
        for c, R, h in BX:
            q = np.abs((np.c_[xy, np.full(len(xy), c[2])] - c) @ R) - h
            d = np.minimum(d, np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0))
        return d - float(W.DOC.RB)

    acc, tg, dr = collections.defaultdict(lambda: np.zeros(4)), sys.argv[1:], []
    for tag in tg:
        o, R = split(tag)
        for p, a in o.items():
            acc[p] += a / len(tg)
        R = R[::2]
        ds, dt = np.hypot(*np.diff(R[:, 1:3], axis=0).T), np.diff(R[:, 0])
        m = np.convolve(ds / dt, np.ones(5) / 5, 'same') > 0.03
        lim = np.clip(P.NEAR_V + (P.CAP_TOP - P.NEAR_V) * np.clip((clr(R[1:, 1:3]) - P.NEAR_D) / P.CAP_BLEND, 0, 1), 0, 0.26)
        L = ds[m].sum()
        near = (ds[m] / lim[m]).sum() - L / 0.26
        dr.append((tag, dt[m].sum(), L, L / 0.26, near, dt[m].sum() - L / 0.26 - near))
    print(f'{len(tg)} 趟平均（交權起到整趟結束）\n\n| 段 | 總共 s | 車停著、手在動 s | 車和手都不動 s | 車在走 s |\n|---|---|---|---|---|')
    for p, a in sorted(acc.items(), key=lambda x: -(x[1][1] + x[1][2])):
        if a[1] + a[2] >= 0.5 or a[0] >= 5:
            print(f'| {p} | ' + ' | '.join('%.1f' % x for x in a) + ' |')
    print('| **全部** | ' + ' | '.join('**%.1f**' % x for x in sum(acc.values())) + ' |')
    print('\n| 趟 | 車在走 s | 走幾 m | 照輪子上限要 s | 離牆、家具太近多花 s | 其他多花 s |\n|---|---|---|---|---|---|')
    for r in dr:
        print('| %s | %.0f | %.1f | %.0f | %.0f | %.0f |' % r)


if __name__ == '__main__':
    main()
