"""確認輪：新版 對「只清掉行人」（加做：＋更早認出）。同一段路配對；碰到人看不一致的段數與配對差 95% 上限，時間只比兩種都走到的段。用法：看確認.py"""
import json, math, os
from math import comb
import numpy as np

D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')
B = 'topo@BACK=0.2,PAD=0.12:np-hr30-wz50-sha60-shz0-sp-ppT120F30-psm40-pst-psa50'
N = {B: '新版', B.replace('-ppT120F30', '-pc'): '只清掉行人', B.replace('-ppT120F30', '-pc').replace('PAD=0.12', 'PAD=0.12,KF_MIN_AGE=0.4,TRIG=0'): '只清掉行人＋更早認出'}


def sign(a, b):
    n = a + b
    return min(1.0, 2 * sum(comb(n, i) for i in range(min(a, b) + 1)) / 2 ** n) if n else 1.0


def wil(x):
    """成對的 Wilcoxon 符號等級檢定（常態近似，兩側）。"""
    x = np.asarray(x, float)
    x = x[x != 0]
    n = len(x)
    if n < 10:
        return float('nan')
    o = np.argsort(np.abs(x)); r = np.empty(n); a = np.abs(x)[o]; i = 0
    while i < n:                                                      # 同大小取平均等級
        j = i
        while j + 1 < n and a[j + 1] == a[i]:
            j += 1
        r[o[i:j + 1]] = (i + j) / 2 + 1
        i = j + 1
    z = (r[x > 0].sum() - n * (n + 1) / 4) / math.sqrt(n * (n + 1) * (2 * n + 1) / 24)
    return math.erfc(abs(z) / math.sqrt(2))


for f in ('確認_擁擠的家', '確認_一般的家', '確認_三張地圖'):
    p = os.path.join(D, f + '.jsonl')
    if not os.path.exists(p):
        continue
    R = {}
    for r in map(json.loads, open(p)):
        if 'err' not in r:
            R.setdefault(r['req'], {})[(r['name'], r['seed'])] = r
    print(f'\n== {f}')
    for m, n in N.items():
        T, b = R.get(m, {}), R.get(B, {})
        K = [k for k in T if k in b]
        w, l = sum(T[k]['hit_dyn'] and not b[k]['hit_dyn'] for k in K), sum(b[k]['hit_dyn'] and not T[k]['hit_dyn'] for k in K)
        d = [T[k]['T'] - b[k]['T'] for k in K if T[k]['ok'] and b[k]['ok']]
        q = max(len(K), 1)
        hi = (w - l) / q + 1.96 * math.sqrt(max((w + l) / q - ((w - l) / q) ** 2, 0) / q)
        print('%-12s %d 段 走到 %d 碰到人 %d（%.1f%%） 撞靜物 %d ｜只有它 %d、只有新版 %d p=%.3f 配對差 %+.1f 百分點（95%% 上限 %+.1f）｜時間差 平均 %+.2f s 中位 %+.2f s p=%.2g ｜離人 20 cm 內 %d ｜加速度中位 %.3f' % (
            n, len(K), sum(T[k]['ok'] for k in K), sum(T[k]['hit_dyn'] for k in K), 100 * sum(T[k]['hit_dyn'] for k in K) / q, sum(T[k].get('hit_sta', 0) for k in K), w, l, sign(w, l), 100 * (w - l) / q, 100 * hi,
            np.mean(d) if d else 0, np.median(d) if d else 0, wil(d) if m != B else 1.0, sum(T[k]['clr_dyn'] < .2 for k in K), np.median([T[k].get('acc', T[k].get('acc_p95', 0)) or 0 for k in K])))
