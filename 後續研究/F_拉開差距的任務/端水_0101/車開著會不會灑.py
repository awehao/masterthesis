"""第 1、2 題：杯子固定在車前（手臂不動），從筆放好開到終點，水晃多高；手臂最多能幫多少。用已經跑完的 Isaac 紀錄（100 Hz 真實底盤位置）。
用法：專案根目錄，車開著會不會灑.py"""
import json, os, sys, importlib
import numpy as np
from multiprocessing import Pool
F = '後續研究/F_拉開差距的任務/'; sys.path.insert(0, F + '端水_離線'); W = importlib.import_module('端水')
DT, X0 = 0.01, 0.50


def smooth(P, r, tau):
    """手臂幫忙的近似上限：杯子走「底盤軌跡前後 tau 秒的平均」（事先知道整條軌跡），離原位置超過 r 的部分只能跟著車。"""
    n = max(1, int(tau / DT)); k = np.hanning(2 * n + 1); k /= k.sum(); Q = np.stack([np.convolve(np.pad(P[:, i], n, mode='edge'), k, 'valid') for i in range(2)], 1)
    d = Q - P; m = np.linalg.norm(d, axis=1); return Q, float(m.max())


def one(a):
    ex, g, s, r, t0, ok = a; L = np.load('evaluation/runs/m8house_d2_unified_%s/log.npz' % r)['L']; L = L[L[:, 0] >= t0][:, :4]
    if len(L) < 1000: return None
    th = np.unwrap(L[:, 3]); P = np.c_[L[:, 1] + X0 * np.cos(th), L[:, 2] + X0 * np.sin(th)]; B = L[:, 1:3]
    def h(P):
        A = np.zeros_like(P); A[1:-1] = (P[2:] - 2 * P[1:-1] + P[:-2]) / DT ** 2; z = W.slosh(A); return float(z.max() * 1e3), float(np.linalg.norm(A, axis=1).max()), int(z.argmax())
    o = dict(ex=ex, g=g, seed=s, run=r, ok=ok, T=len(L) * DT); o['h'], o['a'], i = h(P); o['t'] = float(L[i, 0]); o['at'] = [round(float(v), 2) for v in L[i, 1:3]]; o['hb'], _, _ = h(B)
    o['sm'] = {}
    for tau in (0.25, 0.5, 1.0): Q, m = smooth(P, .05, tau); o['sm'][str(tau)] = (h(Q)[0], m * 1e3)
    return o


if __name__ == '__main__':
    J = []
    for ex, gs in (('任務甲_第二次比較', ('normal', 'new', 'stop')), ('行人時間範圍_0101', ('new', 'stop'))):
        for g in gs:
            S = {}
            for l in open(F + ex + '/' + g + '/isaac.jsonl'):
                d = json.loads(l)
                if 'no_data' not in d['verdict'] and d['marks'].get('pen_binned'): S[d['seed']] = d
            J += [(ex, g, s, d['run'], d['marks']['pen_binned'] + 2.0, d['verdict'].startswith('OK')) for s, d in S.items()]
    with Pool(8) as p: A = [x for x in p.map(one, J, chunksize=2) if x]
    json.dump(A, open(F + '端水_0101/車開著會不會灑.json', 'w'), ensure_ascii=False)
    for ex in ('任務甲_第二次比較', '行人時間範圍_0101'):
        for g in ('normal', 'new', 'stop'):
            V = [a for a in A if a['ex'] == ex and a['g'] == g and a['ok']]
            if not V: continue
            h = np.array([a['h'] for a in V]); print(ex, g, 'n=%d 晃高 中位 %.1f 最大 %.1f mm｜>5 %d >10 %d｜最大加速度中位 %.2f｜杯子在車中心 中位 %.1f >10 %d' % (len(V), np.median(h), h.max(), (h > 5).sum(), (h > 10).sum(), np.median([a['a'] for a in V]), np.median([a['hb'] for a in V]), sum(a['hb'] > 10 for a in V)))
            for t in ('0.25', '0.5', '1.0'):
                q = np.array([a['sm'][t] for a in V]); print('     手臂平均 ±%s 秒：晃高中位 %.1f，>10 %d｜手要動 中位 %.0f 最多 %.0f mm' % (t, np.median(q[:, 0]), (q[:, 0] > 10).sum(), np.median(q[:, 1]), q[:, 1].max()))
