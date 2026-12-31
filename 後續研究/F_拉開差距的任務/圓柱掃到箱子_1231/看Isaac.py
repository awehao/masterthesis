"""圓柱掃到箱子的修法：hit／hitrl＝撞過的 4 趟重跑；arc＝801–808 新版（跟 看不到圓柱_1231/fixon 同情況比）。
用法：env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 看Isaac.py"""
import json, os, sys
import numpy as np
M = '/home/howardchen/masterthesis/'; D = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [D, M + 'evaluation/b_weight', M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import isaac_cmp as I
from 看放盒 import one


def load(p):
    A = {}
    if not os.path.exists(p): return A
    for r in map(json.loads, open(p)):
        try: x = I.extra(r) or {}
        except Exception: x = {}                                      # noqa: BLE001
        ev = json.load(open(M + 'evaluation/runs/m8house_d2_unified_%s/sup.json' % r['run'])); ev = ev if isinstance(ev, list) else ev['events']
        g = [e for e in ev if e['what'] == 'pick_goal']
        A[r['seed']] = dict(r=r, ja=x.get('ja'), o=one(r['run']), n_re=sum(e['what'] == 'pick_select_retry' for e in ev), v=g[0].get('v_g') if g else None, back=sum(e['what'] == 'look_back' and bool(e.get('back')) for e in ev))
    return A


if __name__ == '__main__':
    S = {k: load(os.path.join(D, k, 'isaac.jsonl')) for k in ('hit', 'hitrl', 'arc')}; S['fixon'] = load(os.path.join(D, '..', '看不到圓柱_1231', 'fixon', 'isaac.jsonl'))
    for k, A in S.items():
        print('==', k)
        for s, a in A.items():
            r, o = a['r'], a['o']; w = r.get('walk_dmin') or 9.55
            print('  %s %d 第 %d 趟 %-32s 整趟 %s 停著 %.1f 急動 %s 離人 %.2f%s｜退 %d 次 重選 %d 次 選位速度 %s｜%s' % (r['group'], s, r['run'], r['verdict'][:32], r.get('mission_s') or '-', r['still_s'], '-' if a['ja'] is None else '%.2f' % a['ja'], w - 0.55, '（碰到人）' if w <= 0.55 else '', a['back'], a['n_re'], a['v'],
                  '沒走到放盒' if not o else '放盒 %.1f s 圓柱底最低 %.3f m 離箱子 %s 水平 %.2f m' % (o['dur'], o['zc'], o['near'][3], o['near'][0])))
    ok = lambda a: a['r']['verdict'].startswith('OK')                  # noqa: E731
    K = [s for s in sorted(set(S['arc']) & set(S['fixon'])) if ok(S['arc'][s]) and ok(S['fixon'][s])]
    for n, g in (('放盒時間', lambda a: a['o']['dur']), ('整趟', lambda a: a['r']['mission_s']), ('手臂急動', lambda a: a['ja'])):
        v = [round(g(S['arc'][s]) - g(S['fixon'][s]), 2) for s in K]
        print('兩邊都成功 %d 種 %s 走高−原本：%s 中位 %+.2f' % (len(K), n, v, np.median(v) if v else 0))
    print('圓柱底最低（走高的全部）', sorted(round(a['o']['zc'], 3) for k in ('hit', 'hitrl', 'arc') for a in S[k].values() if a['o'])[:5])
