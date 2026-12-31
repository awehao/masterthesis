"""看不到圓柱的修法：stuck＝正式比較卡住的 9 趟開著重跑；off／on＝8 種新情況各一趟（配對）。成功要另外看有沒有碰到人（walk_dmin ≤ 0.55）。
用法：env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 看Isaac.py"""
import json, os, sys
import numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation/b_weight', M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import isaac_cmp as I
D = os.path.dirname(os.path.abspath(__file__))


def look(run):
    ev = json.load(open(f'{M}evaluation/runs/m8house_d2_unified_{run}/sup.json')).get('events', [])
    return ' '.join('%s@%.0f' % ('轉' if e['on'] else '回', e['t']) for e in ev if e.get('what') == 'head_look') or '沒啟動'


A = {}
for c in ('stuck', 'off', 'on'):
    f = os.path.join(D, c, 'isaac.jsonl')
    if not os.path.exists(f):
        continue
    print('==', c)
    for r in map(json.loads, open(f)):
        try:
            x = I.extra(r) or {}
        except Exception as e:                                        # noqa: BLE001
            x = dict(err=repr(e))
        j = next((x[k] for k in ('ja',) if x.get(k) is not None), float('nan'))
        A.setdefault(c, {})[r['seed']] = (r, j)
        print('  %s %d 第 %d 趟 %-34s 整趟 %s 圓柱放好 %s 停著 %.1f 手臂急動 %.2f 離人 %.2f%s｜轉頭 %s %s' % (r['group'], r['seed'], r['run'], r['verdict'], r.get('mission_s') or '-', r['marks'].get('cyl_binned') or '-', r['still_s'], j,
              (r.get('walk_dmin') or 9.55) - 0.55, '（碰到人）' if (r.get('walk_dmin') or 9) <= 0.55 else '', look(r['run']), x.get('err', '')))
if 'on' in A and 'off' in A:
    K = [s for s in sorted(set(A['on']) & set(A['off'])) if all(A[c][s][0]['verdict'].startswith('OK') for c in ('on', 'off'))]
    d = lambda g: [round(g(A['on'][s]) - g(A['off'][s]), 2) for s in K]                                                                # noqa: E731
    for n, g in (('整趟', lambda a: a[0]['mission_s']), ('到圓柱放好', lambda a: a[0]['marks']['cyl_binned']), ('停著', lambda a: a[0]['still_s']), ('手臂急動', lambda a: a[1])):
        v = d(g)
        print('兩邊都成功 %d 種，%s 開−關：%s 中位 %+.2f 平均 %+.2f' % (len(K), n, v, np.median(v) if v else 0, np.mean(v) if v else 0))
