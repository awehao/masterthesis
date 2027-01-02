"""已有的 Isaac 紀錄（擁擠的家、移動中夾取）：站位前方引導點（途經點最後一個）離茶几旁箱子多近，跟「選好站位到抬起」花多久、途中停多久的關係。專案根目錄跑。"""
import glob, json, math, os
import numpy as np
C = [[0.95, 3.0], [0.95, 5.4]]; D = os.path.dirname(os.path.abspath(__file__))
dbox = lambda p: min(math.hypot(max(abs(p[0] - c[0]) - 0.2, 0), max(abs(p[1] - c[1]) - 0.2, 0)) for c in C)   # noqa: E731
X = {x['run']: x for x in json.load(open(D + '/途經點離箱子多近.json'))}; rep = {x['run'] for x in X.values() if x['new'] is not None}; out = []
for run, x in X.items():
    p = 'evaluation/runs/m8house_d2_unified_%s/' % run
    e = next(json.loads(l[l.index('{'):]) for l in open(p + 'sup.log') if '"pick_goal"' in l and '"side"' in l); pc, b = e['via'][-1], np.array(e['base'][:2])
    ev = json.load(open(p + 'd2_d2w.json'))['events']; g = lambda w: next((q['t'] for q in ev if q.get('what') == w), None); a, z = g('pick_start'), g('pick_lifted')   # noqa: E731
    if a is None: continue
    L = np.load(p + 'log.npz', allow_pickle=True)['L']; m = (L[:, 0] >= a) & (L[:, 0] <= (z or a + 60)); T, Q = L[m, 0][::10], L[m, 1:3][::10]; best = (0.0, None)
    for i in range(0, len(T), 5):
        r = float(np.hypot(*(Q[i] - b)))
        if Q[i][1] > 6 or r < 0.15: continue
        far = np.nonzero(np.hypot(*(Q[i:] - Q[i]).T) >= 0.12)[0]; k = i + (far[0] if len(far) else len(Q) - i - 1)
        if T[k] - T[i] > best[0]: best = (round(float(T[k] - T[i]), 1), Q[i].round(2).tolist(), round(r, 2))
    out.append(dict(run=run, src=x['src'], seed=x['seed'], g=x['g'], dc=round(dbox(pc), 3), pc=[round(v, 2) for v in pc], b=b.round(2).tolist(), dt=None if z is None else round(z - a, 1), stop=best, via_bad=run in rep))
json.dump(out, open(D + '/引導點離箱子多近.json', 'w'), ensure_ascii=False)
for lo, hi in ((0, .3), (.3, .36), (.36, .42), (.42, .5), (.5, 9)):
    S = [o for o in out if lo <= o['dc'] < hi and not o['via_bad']]; t = np.array([o['dt'] for o in S if o['dt']] or [np.nan]); st = np.array([o['stop'][0] for o in S] or [0])
    print('引導點離箱子 %.2f–%.2f m：%3d 趟｜選好到抬起 中位 %.1f、超過 20 秒 %d｜中途 12 公分內停 ≥6 秒 %d 趟、≥10 秒 %d 趟｜沒抬起 %d' % (lo, hi, len(S), np.nanmedian(t), (t > 20).sum(), (st >= 6).sum(), (st >= 10).sum(), sum(o['dt'] is None for o in S)))
print('停 ≥8 秒的趟：'); [print(o) for o in sorted(out, key=lambda o: -o['stop'][0]) if o['stop'][0] >= 8]
