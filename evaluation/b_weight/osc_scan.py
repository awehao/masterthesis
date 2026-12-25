#!/usr/bin/env python3
"""完整任務替身趟的震盪掃描（12/25 Howard「更順暢、不要震盪、成功率更高」）。
每個段落（操作 × 控制器段落 pick_phase／pass_phase）量：
  rev_b／rev_a：底盤三軸（車體 vx、vy、w）／手臂六關節速度「反向」次數每秒（遲滯門檻 REV_B、REV_W、REV_A，過門檻才算一次；取最大的一軸）
  hb／ha：速度去掉 HP_S 秒移動平均後的 RMS（來回抖的大小；底盤 m/s、手臂 rad/s）
  f：去均值後能量最大的頻率（Hz）
用法：osc_scan.py TAG [TAG ...]（同組多趟取時間加權平均）"""
import collections
import json
import os
import sys

import numpy as np

D = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'results/motm_direct/d2')
DT, HP_S, REV_B, REV_W, REV_A = 0.01, 0.6, 0.015, 0.03, 0.04


def ma(x, k):
    k = max(1, int(k)) | 1
    p = np.pad(x, ((k // 2, k // 2), (0, 0)), mode='edge')
    c = np.cumsum(np.vstack([np.zeros((1, x.shape[1])), p]), axis=0)
    return (c[k:] - c[:-k]) / k


def reversals(v, th):
    s, n = 0, 0
    for x in v:
        if x > th and s != 1:
            n += s != 0
            s = 1
        elif x < -th and s != -1:
            n += s != 0
            s = -1
    return n


def segs(tag):
    w = json.load(open(os.path.join(D, tag + '_d2w.json')))
    ev = w['events']
    R = np.load(os.path.join(D, tag + '_stub.npz'))['rows']
    first = lambda n: next((e['t'] for e in ev if e['what'] == n), None)   # noqa: E731
    bins = [e['t'] for e in ev if e['what'] == 'pick_binned']
    ms = [(first('d2_takeover'), '1開門'), (first('pass_start'), '2圓柱'), (bins[0] if bins else None, '3取筆'),
          (bins[1] if len(bins) > 1 else None, '4關抽屜'), (first('pick_dr_closed'), '5回程門'), (first('pick_door_closed'), '6回起點')]
    cut = sorted([(t, 'op', n) for t, n in ms if t is not None]
                 + [(e['t'], 'ph', str(e.get('phase') or e.get('to'))) for e in ev if e['what'] in ('pick_phase', 'pass_phase')], key=lambda c: c[0])
    end = first('world_end') or R[-1, 0]
    op, ph, out = None, '(導航/開門)', []
    for i, (t, k, n) in enumerate(cut):
        if k == 'op':
            op = n
        else:
            ph = n
        t1 = cut[i + 1][0] if i + 1 < len(cut) else end
        if op and t1 - t > 0.05:
            out.append((op, ph, t, t1))
    return R, out


def measure(R, a, b):
    m = (R[:, 0] >= a) & (R[:, 0] < b)
    if m.sum() < 30:
        return None
    vb = ma(R[m, 11:14], 5)
    qd = ma(np.gradient(R[:, 4:10], DT, axis=0)[m], 5)
    T = b - a
    hb = vb[:, :2] - ma(vb[:, :2], HP_S / DT)
    ha = qd - ma(qd, HP_S / DT)
    rb = max(reversals(vb[:, 0], REV_B), reversals(vb[:, 1], REV_B), reversals(vb[:, 2], REV_W))
    ra = max(reversals(qd[:, j], REV_A) for j in range(6))
    x = ha[:, int(np.argmax((ha ** 2).mean(0)))]
    F = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2
    f = np.fft.rfftfreq(len(x), DT)
    return dict(T=T, rb=rb, ra=ra, hb=float((hb ** 2).sum(1).mean()), ha=float((ha ** 2).sum(1).mean()), f=float(f[1:][np.argmax(F[1:])]) if len(F) > 1 else 0.0)


def scan(tags):
    A = collections.OrderedDict()
    for tag in tags:
        R, S = segs(tag)
        for op, ph, a, b in S:
            r = measure(R, a, b)
            if r:
                A.setdefault((op, ph), []).append(r)
    out = {}
    for k, v in A.items():
        T = sum(x['T'] for x in v)
        out[k] = dict(T=T / len(tags), rb=sum(x['rb'] for x in v) / T, ra=sum(x['ra'] for x in v) / T,
                      nb=sum(x['rb'] for x in v) / len(tags), na=sum(x['ra'] for x in v) / len(tags),
                      hb=(sum(x['hb'] * x['T'] for x in v) / T) ** 0.5, ha=(sum(x['ha'] * x['T'] for x in v) / T) ** 0.5,
                      f=float(np.median([x['f'] for x in v])))
    return out


if __name__ == '__main__':
    o = scan(sys.argv[1:])
    print('操作    段落            時間s | 底盤反向(次/趟, 次/s) 抖動mm/s | 手臂反向(次/趟, 次/s) 抖動mrad/s 主頻Hz')
    for (op, ph), r in o.items():
        print(f"{op:<6} {ph:<14}{r['T']:7.1f} | {r['nb']:5.1f} {r['rb']:5.2f} {1e3*r['hb']:7.1f} | {r['na']:5.1f} {r['ra']:5.2f} {1e3*r['ha']:7.1f} {r['f']:5.1f}")
