"""三次比較（第一次、第二次、補驗）的新版、停車操作：分三段看靠近行人的趟數，找「新版比較常碰到人」的差別在哪一段。
用法：專案根目錄跑。寫出 三次合看.json"""
import json, os
import numpy as np
from math import comb
from multiprocessing import Pool
F = '後續研究/F_拉開差距的任務/'; EX = ['任務甲_考試', '任務甲_第二次比較', '行人時間範圍_0101']; N = ['起點區去程', '客廳', '起點區回程']


def one(a):
    ex, m, s, r, v, wd = a; D = 'evaluation/runs/m8house_d2_unified_%s/' % r
    R = json.load(open(D + 'result.json')); G = np.array(R['walkers']['log'], float); tg = G[:, 0]; P = G[:, 1:].reshape(len(G), -1, 2); nm = [n.split('_')[-1] for n in R['walkers']['names']]
    L = np.load(D + 'log.npz')['L']; x = np.interp(tg, L[:, 0], L[:, 1]); y = np.interp(tg, L[:, 0], L[:, 2]); q = np.hypot(P[:, :, 0] - x[:, None], P[:, :, 1] - y[:, None]); dm = q.min(1); dt = float(np.median(np.diff(tg)))
    i = int(np.argmax(y > 0.3)) if (y > 0.3).any() else len(y); j = len(y)
    if i < len(y):
        k = np.where((y < 0.3) & (np.arange(len(y)) > i + int(60 / dt)))[0]
        if len(k): j = int(k[0])
    st = np.where(np.arange(len(y)) < i, 0, np.where(np.arange(len(y)) < j, 1, 2)); o = dict(ex=ex, m=m, seed=s, run=r, ok=v.startswith('OK'), touch=wd <= 0.55 or (wd <= 0.56 and ('gripper_force_over' in v or 'base_contact' in v)))
    # 在起點區裡（離開起點之後、y<-0.9）待多久；車速
    sp = np.hypot(np.gradient(x, tg), np.gradient(y, tg)); o['seg'] = []
    for k in range(3):
        w = st == k
        if not w.any(): o['seg'].append(None); continue
        h = int(np.where(w)[0][np.argmin(dm[w])]); lane = w & (y > -4.1) & (y < -2.05)
        o['seg'].append(dict(d=float(dm[w].min()), t=float(tg[h]), who=nm[int(q[h].argmin())], at=[round(float(x[h]), 2), round(float(y[h]), 2)], dur=float(w.sum() * dt), lane_s=float(lane.sum() * dt), v=float(np.median(sp[lane])) if lane.any() else None))
    return o


def mc(b, c):
    n = b + c
    return 1.0 if not n else min(1.0, 2 * sum(comb(n, k) for k in range(min(b, c) + 1)) / 2 ** n)


if __name__ == '__main__':
    J = []
    for ex in EX:
        for m in ('new', 'stop'):
            S = {}
            for l in open(F + ex + '/' + m + '/isaac.jsonl'):
                d = json.loads(l)
                if 'no_data' not in str(d.get('verdict')): S[d['seed']] = d
            J += [(ex, m, s, d['run'], str(d['verdict']), d.get('walk_dmin') or 9.0) for s, d in S.items()]
    with Pool(int(os.environ.get('NP', '4'))) as p: A = p.map(one, J)
    json.dump(A, open(F + '行人時間範圍_0101/三次合看.json', 'w'), ensure_ascii=False)
    for g in EX + ['合計', '前兩次']:
        ex = EX if g == '合計' else EX[:2] if g == '前兩次' else [g]; T = {m: {(r['ex'], r['seed']): r['touch'] for r in A if r['m'] == m and r['ex'] in ex} for m in ('new', 'stop')}; K = [k for k in T['new'] if k in T['stop']]
        b = sum(T['new'][k] and not T['stop'][k] for k in K); c = sum(T['stop'][k] and not T['new'][k] for k in K); print('%s：%d 種，碰到人 新版 %d 停車 %d，只有新版 %d 只有停車 %d p=%.4f' % (g, len(K), sum(T['new'][k] for k in K), sum(T['stop'][k] for k in K), b, c, mc(b, c)))
        for k in range(3):
            for m, z in (('new', '新版'), ('stop', '停車')):
                V = [r['seg'][k] for r in A if r['m'] == m and r['ex'] in ex and r['seg'][k]]; d = np.array([v['d'] for v in V]); ls = [v['lane_s'] for v in V]; vv = [v['v'] for v in V if v['v'] is not None]
                print('   %s %s n=%d' % (N[k], z, len(d)), ' '.join('≤%.2f:%d' % (c, (d <= c).sum()) for c in (.5505, .6, .7, .8, 1.0, 1.5)), '走道裡 %.0f 秒 車速 %s' % (np.median(ls), '%.2f' % np.median(vv) if vv else '-'))
