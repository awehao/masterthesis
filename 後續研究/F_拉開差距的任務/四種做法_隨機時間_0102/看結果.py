"""四種做法、行人時間 0～1000 秒隨機（最後的設定）。隨時可跑；規則見 README。
用法：env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 看結果.py"""
import json, math, os, sys
import numpy as np
from multiprocessing import Pool
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation/b_weight', M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import isaac_cmp as I
D = os.path.dirname(os.path.abspath(__file__)); N = [('new', '新版'), ('stop', '停車操作'), ('holistic', 'Holistic'), ('rl', '強化學習')]


def one(r):
    try: x = I.extra(r) or {}
    except Exception as e: x = {'err': repr(e)}                        # noqa: BLE001
    x['ok'] = r['verdict'].startswith('OK'); d = r.get('walk_dmin') or 9.0; x['touch'] = d <= 0.55 or (d <= 0.56 and any(w in r['verdict'] for w in ('gripper_force_over', 'base_contact'))); x['good'] = x['ok'] and not x['touch']   # 模擬器有時不回報碰到人的接觸力 ⇒ 用距離另外判
    if not x['touch'] and not os.environ.get('ONLY_DIST'):              # 01/02 跑完後補：模擬器的接觸紀錄直接寫到行人 ⇒ 也算（車角先碰到時，距離會略大於 0.56；ONLY_DIST=1 ＝開跑前寫的算法）
        try: w = ((json.load(open(M + 'evaluation/runs/m8house_d2_unified_%s/result.json' % r['run'])).get('latch') or {}).get('who') or '')
        except Exception: w = ''                                       # noqa: BLE001
        if 'walker' in w: x['touch'] = True; x['good'] = False
    x['far'] = x['good'] and x.get('clr') is not None and x['clr'] >= 0.20
    return x


def mcnemar(b, c):
    n = b + c
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, k) for k in range(min(b, c) + 1)) / 2 ** n)


def holm(P):
    o = sorted(P, key=P.get); m, q = 0.0, {}
    for i, k in enumerate(o): m = max(m, min(1.0, P[k] * (len(o) - i))); q[k] = m
    return q


if __name__ == '__main__':
    A = {}
    with Pool(int(os.environ.get('NP', '4'))) as pool:
        for k, _ in N + [('normal', '')]:
            f = '%s/%s/isaac.jsonl' % (D, k)
            if os.path.exists(f):
                R = [json.loads(l) for l in open(f)]; A[k] = {r['seed']: (r, x) for r, x in zip(R, pool.map(one, R))}
    if 'normal' in A:
        V = list(A['normal'].values()); print('一般的家（新版）：成功 %d／%d，碰到人 %d，整趟中位 %.0f 秒，手臂急動中位 %.2f' % (sum(x['good'] for _, x in V), len(V), sum(x['touch'] for _, x in V), np.median([r['mission_s'] for r, x in V if x['ok']] or [np.nan]), np.median([x['ja'] for _, x in V if x['ok'] and x.get('ja') is not None] or [np.nan])))
        print('   失敗', [(s, r['run'], r['verdict'][5:]) for s, (r, x) in sorted(A['normal'].items()) if not x['ok']])
    for k, nm in N:
        if k not in A: continue
        V = list(A[k].values()); g = sum(x['good'] for _, x in V); lo, hi = I.wilson(g, len(V)); G = [(r, x) for r, x in V if x['good']]
        m = lambda q: float(np.median([d[q] for r, x in G for d in (x, r) if d.get(q) is not None]) if G else np.nan)                 # noqa: E731
        print('%s 成功且沒碰到人 %d／%d（95%% %.0f～%.0f%%）｜模擬器判成功 %d｜車身碰到人 %d 趟｜成功且全程離人 20 公分以上 %d｜整趟 %.0f 秒 停著 %.1f 手臂急動 %.2f 離人最近 %.2f' % (nm, g, len(V), 100 * lo, 100 * hi, sum(x['ok'] for _, x in V), sum(x['touch'] for _, x in V), sum(x['far'] for _, x in V), m('mission_s'), m('still_s'), m('ja'), m('clr')))
        print('   沒成功', [(s, r['run'], '判成功但碰到人' if x['ok'] else r['verdict'][5:]) for s, (r, x) in sorted(A[k].items()) if not x['good']])
    P = {}
    for k, nm in N[1:]:
        if k not in A or 'new' not in A: continue
        S = sorted(set(A[k]) & set(A['new'])); g = lambda q, s: A[q][s][1]['good']; b = sum(g('new', s) and not g(k, s) for s in S); c = sum(g(k, s) and not g('new', s) for s in S); P[k] = mcnemar(b, c)   # noqa: E731
        h = lambda q, s: A[q][s][1]['touch']; b1 = sum(h('new', s) and not h(k, s) for s in S); c1 = sum(h(k, s) and not h('new', s) for s in S); print('碰到人 只有新版 %d、只有%s %d，p＝%.3f' % (b1, nm, c1, mcnemar(b1, c1)))   # noqa: E731
        T = [s for s in S if g('new', s) and g(k, s)]; d = lambda q, w: [A['new'][s][w][q] - A[k][s][w][q] for s in T if A['new'][s][w].get(q) is not None and A[k][s][w].get(q) is not None]             # noqa: E731
        t, j = d('mission_s', 0), d('ja', 1)
        print('新版對%s：同情況 %d 種，只有新版成功 %d、只有它成功 %d，p＝%.3f｜都成功 %d 種：整趟中位差 %+.1f 秒（新版較快 %d）、手臂急動中位差 %+.2f（新版較小 %d）' % (nm, len(S), b, c, P[k], len(T), np.median(t) if t else np.nan, sum(v < 0 for v in t), np.median(j) if j else np.nan, sum(v < 0 for v in j)))
    f0 = M + '後續研究/F_拉開差距的任務/行人時間範圍_0101/%s/isaac.jsonl'                # 規則事先寫好：新版對停車操作的碰到人，跟補驗 40 對合起來看
    if 'new' in A and 'stop' in A:
        with Pool(4) as pool: B = {q: {r['seed']: x for r, x in zip(R, pool.map(one, R))} for q in ('new', 'stop') for R in [[json.loads(l) for l in open(f0 % q)]]}
        Z = [(A['new'][s][1], A['stop'][s][1]) for s in set(A['new']) & set(A['stop'])] + [(B['new'][s], B['stop'][s]) for s in set(B['new']) & set(B['stop'])]
        b = sum(x['touch'] and not y['touch'] for x, y in Z); c = sum(y['touch'] and not x['touch'] for x, y in Z); print('跟補驗合起來 %d 對：碰到人 新版 %d、停車操作 %d；只有新版 %d、只有停車操作 %d，p＝%.3f' % (len(Z), sum(x['touch'] for x, _ in Z), sum(y['touch'] for _, y in Z), b, c, mcnemar(b, c)))
    if len(P) > 1: print('三個對手一起修正（Holm）', {k: round(v, 3) for k, v in holm(P).items()})
