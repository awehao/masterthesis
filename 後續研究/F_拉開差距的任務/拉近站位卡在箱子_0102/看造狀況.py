"""故意造出狀況的快速模擬（標準在 README）：vt＝途經點排錯（開關 PICK_VIA_NOW）、st＝導航提早轉去下一站（開關 PICK_STUCK）。0＝關、1＝開。專案根目錄跑。"""
import json, os
import numpy as np
D = os.path.dirname(os.path.abspath(__file__)); R = {}
for f in ('造狀況', '造狀況2'):
    if os.path.exists(D + '/%s/runs.jsonl' % f):
        for l in open(D + '/%s/runs.jsonl' % f): r = json.loads(l); R[r['tag'].rstrip('r')] = r


def one(tag):
    if tag not in R: return None
    r = R[tag]; p = 'evaluation/results/motm_direct/d2/' + r['tag']; ev = json.load(open(p + '_d2w.json'))['events']; z = np.load(p + '_stub.npz', allow_pickle=True)['rows']; g = lambda w: next((e for e in ev if e.get('what') == w), None)   # noqa: E731
    S = [json.loads(l[l.index('{'):]) for l in open(p + '.sup.log') if '{' in l and any(w in l for w in ('"pick_goal"', '"pick_via_now"', '"pick_stuck"'))]
    a, c = g('pick_start'), g('pick_lifted'); o = dict(why=[w for w in r.get('why', []) if 'abort' in w][:1], start=a and round(a['t'], 1), s2l=a and c and round(c['t'] - a['t'], 1)); pg = next((e for e in S if e['what'] == 'pick_goal' and e.get('side')), None)
    o['made'] = None if pg is None else (pg['via'][:1] == [[0.61, 2.38]] or any(e.get('old') for e in S if e['what'] == 'pick_via_now') if tag[0] == 'v' else True)
    o['stuck'] = next(((round(e['t'], 1), e['d']) for e in S if e['what'] == 'pick_stuck'), None); o['via'] = pg and [[round(x, 2) for x in v] for v in pg['via']]
    if a:
        b = np.array(a['base_goal'][:2]); t = z[:, 0].astype(float); Q = z[:, 1:3].astype(float); m = (t >= a['t']) & (t <= (c['t'] if c else a['t'] + 90)); T, Q = t[m][::10], Q[m][::10]; best = (0.0, None, None)
        for i in range(0, len(T), 3):
            d = float(np.hypot(*(Q[i] - b)))
            if d < .25 or Q[i][1] > 6: continue
            far = np.nonzero(np.hypot(*(Q[i:] - Q[i]).T) >= .12)[0]; k = i + (far[0] if len(far) else len(Q) - i - 1)
            if T[k] - T[i] > best[0]: best = (round(float(T[k] - T[i]), 1), Q[i].round(2).tolist(), round(d, 2))
        o['stop'] = best
    return o


for k, nm in (('vt', '箱子角（途經點排錯）'), ('st', '站位旁（導航一開始就轉走，沒造出對的狀況）'), ('su', '站位旁（離站位 0.55 公尺內才轉走）')):
    print('==', nm); X = []
    for s in ('1405', '1420', '1404', '1406', '1407', '806'):
        a, b = one('%s0_%s' % (k, s)), one('%s1_%s' % (k, s)); X.append((a, b)); print(s, '關', a); print('    ', '開', b)
    lim = 6.0 if k == 'vt' else 5.0
    for i, n in ((0, '關'), (1, '開')):
        V = [x[i] for x in X if x[i]]; t = [v['s2l'] for v in V if v['s2l']]; print(n, '共', len(V), '造成功', sum(bool(v['made']) for v in V), '｜停 ≥6 秒', sum(v.get('stop', (0,))[0] >= 6 for v in V), '｜停 ≥%.0f 秒' % lim, sum(v.get('stop', (0,))[0] >= lim for v in V), '｜有抬起', len(t), '選好到抬起中位', np.median(t) if t else None)
