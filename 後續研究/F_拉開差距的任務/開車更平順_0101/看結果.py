"""第 3 步（Isaac）的結果：車的加速度上限 1.0 對原來。用法：專案根目錄，看結果.py"""
import importlib.util, json, os, sys
import numpy as np
D = os.path.dirname(os.path.abspath(__file__)); sp = importlib.util.spec_from_file_location('v', D + '/../行人時間範圍_0101/看結果.py'); V = importlib.util.module_from_spec(sp); sp.loader.exec_module(V)


def hard(r):
    """整趟車速（世界座標）在 0.1 秒內變化超過 1、2、3 m/s² 的次數（隔 0.5 秒以上算不同次）、最大。"""
    L = np.load('evaluation/runs/m8house_d2_unified_%s/log.npz' % r)['L'][:, :4]; v = np.gradient(L[:, 1:3], .01, axis=0); d = np.linalg.norm(v[10:] - v[:-10], axis=1) / .1
    return [int((np.diff(np.where(d > c)[0], prepend=-999) > 50).sum()) for c in (1, 2, 3)] + [float(d.max())]


A = {}
for m in ('off', 'on'):
    A[m] = {}
    for l in open('%s/%s/isaac.jsonl' % (D, m)):
        r = json.loads(l); x = V.one(r); x['hard'] = hard(r['run']); A[m][r['seed']] = (r, x)
K = [s for s in A['off'] if s in A['on']]; md = lambda m, S, f: np.median([f(*A[m][s]) for s in S]) if S else float('nan')
for nm, S in (('一般的家', [s for s in K if s >= 1321]), ('擁擠的家', [s for s in K if s < 1321])):
    if not S: continue
    for m, z in (('off', '原來'), ('on', '上限 1.0')):
        print('%s %s：%d 種 成功而且沒碰到人 %d 碰到人 %d｜整趟 %.0f 秒 手臂急動 %.2f｜急加減速 >1：%.0f >2：%.0f >3：%.0f 次 最大 %.1f' % (nm, z, len(S), sum(A[m][s][1]['good'] for s in S), sum(A[m][s][1]['touch'] for s in S),
              *[np.median([f(*A[m][s]) for s in S if A[m][s][1]['ok']]) for f in (lambda r, x: r['mission_s'], lambda r, x: x['ja'])], *[np.median([A[m][s][1]['hard'][i] for s in S if A[m][s][1]['ok']]) for i in range(4)]))
B = [s for s in K if A['off'][s][1]['ok'] and A['on'][s][1]['ok']]
if B:
    d = lambda f: [f(*A['on'][s]) - f(*A['off'][s]) for s in B]; t = d(lambda r, x: r['mission_s']); j = d(lambda r, x: x['ja']); print('都做完 %d 種：整趟差 中位 %+.1f 秒、手臂急動差 %+.2f（變小 %d）、超過 2 m/s² 次數差 %+.0f（變少 %d）' % (len(B), np.median(t), np.median(j), sum(x < 0 for x in j), np.median(d(lambda r, x: x['hard'][1])), sum(x < 0 for x in d(lambda r, x: x['hard'][1]))))
a = sum(A['on'][s][1]['touch'] and not A['off'][s][1]['touch'] for s in K); b = sum(A['off'][s][1]['touch'] and not A['on'][s][1]['touch'] for s in K); print('碰到人：只有上限 1.0 %d、只有原來 %d，p＝%.3f' % (a, b, V.mcnemar(a, b)))
for m in A: print(m, '沒成功', [(s, r['run'], r['verdict'][5:] if not x['ok'] else '碰到人') for s, (r, x) in sorted(A[m].items()) if not x['good']])
