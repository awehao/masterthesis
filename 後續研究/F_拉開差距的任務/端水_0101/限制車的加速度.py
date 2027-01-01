"""第 2 題補充（看到「全部會灑」之後加的）：不用手臂，只把車的加速度限制住，還會不會灑？以及整趟裡車子多常急轉急停。
加速度＝底盤世界座標速度在 0.1 秒內的變化；限制器＝速度變化率不超過 A 的直線追趕（跟原本的位置會差一點，列出差多少）。用法：專案根目錄。"""
import json, sys, importlib
import numpy as np
from multiprocessing import Pool
F = '後續研究/F_拉開差距的任務/'; sys.path.insert(0, F + '端水_離線'); W = importlib.import_module('端水'); DT, X0 = .01, .5


def lim(V, A):
    o = np.empty_like(V); v = V[0].copy(); m = A * DT
    for i in range(len(V)):
        d = V[i] - v; n = np.linalg.norm(d); v = v + (d if n <= m else d * m / n); o[i] = v
    return o


def one(a):
    ex, g, s, r, t0 = a; L = np.load('evaluation/runs/m8house_d2_unified_%s/log.npz' % r)['L'][:, :4]; T = L[:, 0]; Z = np.load('evaluation/runs/m8house_d2_unified_%s/log.npz' % r)['L'][:, 41]
    V = np.gradient(L[:, 1:3], DT, axis=0); k = 10; dv = np.linalg.norm(V[k:] - V[:-k], axis=1) / (k * DT); o = dict(ex=ex, g=g, seed=s, run=r)
    for c in (1, 2, 3):                                                      # 幾次（相隔 0.5 秒以上算不同次）
        j = np.where(dv > c)[0]; o['n%d' % c] = int((np.diff(j, prepend=-999) > 50).sum())
    o['amax'] = float(dv.max()); j = np.where(dv > 2)[0]; o['t2'] = [round(float(T[x]), 1) for x in j[np.diff(j, prepend=-999) > 50]]
    w = T >= t0; B = L[w]; th = np.unwrap(B[:, 3]); om = np.gradient(th, DT); Vb = np.gradient(B[:, 1:3], DT, axis=0)
    for A in (None, 2.0, 1.0, .5):
        v2 = Vb if A is None else lim(Vb, A); w2 = om if A is None else lim(om[:, None], A / .35)[:, 0]
        p = B[0, 1:3] + np.cumsum(v2, 0) * DT; h = th[0] + np.cumsum(w2) * DT; P = np.c_[p[:, 0] + X0 * np.cos(h), p[:, 1] + X0 * np.sin(h)]
        Q = np.zeros_like(P); Q[1:-1] = (P[2:] - 2 * P[1:-1] + P[:-2]) / DT ** 2; o['h_%s' % A] = float(W.slosh(Q).max() * 1e3); o['lag_%s' % A] = float(np.linalg.norm((p - B[:, 1:3])[200:] , axis=1).max() * 1e3)
    return o


if __name__ == '__main__':
    J = []
    for ex, gs in (('任務甲_第二次比較', ('normal', 'new', 'stop', 'holistic', 'rl')), ('行人時間範圍_0101', ('new', 'stop'))):
        for g in gs:
            S = {}
            for l in open(F + ex + '/' + g + '/isaac.jsonl'):
                d = json.loads(l)
                if d['verdict'].startswith('OK'): S[d['seed']] = d
            J += [(ex, g, s, d['run'], d['marks']['pen_binned'] + 2.) for s, d in S.items() if d['marks'].get('pen_binned')]
    with Pool(8) as p: R = p.map(one, J, chunksize=2)
    json.dump(R, open(F + '端水_0101/限制車的加速度.json', 'w'), ensure_ascii=False)
    for ex in ('任務甲_第二次比較', '行人時間範圍_0101'):
        for g in ('normal', 'new', 'stop', 'holistic', 'rl'):
            V = [r for r in R if r['ex'] == ex and r['g'] == g]
            if not V: continue
            md = lambda k: np.median([r[k] for r in V]); print(ex[:5], g, 'n=%d 整趟急加減速 >1:%.0f 次 >2:%.0f 次 >3:%.0f 次 最大 %.1f m/s²' % (len(V), md('n1'), md('n2'), md('n3'), md('amax')), '｜'.join('限 %s：晃 %.1f mm 灑 %d 最大位置差 %.0f mm' % (A, md('h_%s' % A), sum(r['h_%s' % A] > 10 for r in V), md('lag_%s' % A)) for A in (None, 2.0, 1.0, .5)))
