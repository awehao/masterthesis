"""任務甲（擁擠的家）五種做法比較：成功率、離人 20 公分以上的成功趟、時間、停著、手臂急動；跟新版同情況配對（McNemar 精確檢定）。隨時可跑，只算已經跑完的。
用法：env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 看結果.py"""
import json, math, os, sys
import numpy as np
from multiprocessing import Pool
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation/b_weight', M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import isaac_cmp as I
D = os.path.dirname(os.path.abspath(__file__)); N = [('new', '新版'), ('stop', '停車操作'), ('holistic', 'Holistic'), ('mpc', '傳統 MPC'), ('rl', '強化學習')]
def one(r):
    try: return I.extra(r) or {}
    except Exception as e: return {'err': repr(e)}
def mcnemar(b, c):
    n = b + c
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, k) for k in range(min(b, c) + 1)) / 2 ** n)
if __name__ == '__main__':
    A = {}
    with Pool(int(os.environ.get('NP', '4'))) as pool:
        for k, nm in N:
            f = '%s/%s/isaac.jsonl' % (D, k)
            if not os.path.exists(f): continue
            R = [json.loads(l) for l in open(f)]; X = pool.map(one, R); A[k] = {r['seed']: (r, x) for r, x in zip(R, X)}
    for k, nm in N:
        if k not in A: continue
        V = list(A[k].values()); ok = [(r, x) for r, x in V if r['verdict'].startswith('OK')]; lo, hi = I.wilson(len(ok), len(V))
        m = lambda q: float(np.median([d[q] for r, x in ok for d in (x, r) if d.get(q) is not None]) if ok else np.nan)
        far = sum(1 for r, x in ok if x.get('clr') is not None and x['clr'] >= 0.20)
        print('%s %d／%d（95%% %.0f～%.0f%%）' % (nm, len(ok), len(V), 100 * lo, 100 * hi), '離人 20 公分以上且成功 %d' % far, '整趟 %.0f 秒 停著 %.1f 手臂急動 %.2f 離人最近中位 %.2f' % (m('mission_s'), m('still_s'), m('ja'), m('clr')))
        print('   失敗', [(s, r['run'], r['verdict'][5:]) for s, (r, x) in sorted(A[k].items()) if not r['verdict'].startswith('OK')])
        if k != 'new' and 'new' in A:
            S = sorted(set(A[k]) & set(A['new'])); g = lambda q, s: A[q][s][0]['verdict'].startswith('OK'); b = sum(g('new', s) and not g(k, s) for s in S); c = sum(g(k, s) and not g('new', s) for s in S)
            print('   同情況 %d 種：只有新版成功 %d、只有它成功 %d，p＝%.3f' % (len(S), b, c, mcnemar(b, c)))
