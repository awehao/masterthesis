#!/usr/bin/env python3
"""避障比較最後報告的表（12/25）。只讀乾淨、沒看過的驗證路線；成對比（同一條路線），時間只比兩邊都到的。
用法：report_final.py [steps|near|wide|methods|pred|flip|need|drop|all]   資料夾預設 後續研究/D_避障比較/data/對照台，可用 VAL= 指定（跑的時候先寫在 ~/.cache/avoid_bench/val）"""
import collections
import json
import math
import os
import sys

import numpy as np

_R = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), '後續研究/D_避障比較/data/對照台')
V = os.path.expanduser(os.environ.get('VAL') or (_R if os.path.isdir(_R) else '~/.cache/avoid_bench/val')) + '/'
T, NP = 'topo@BACK=0.2,PAD=0.12', 'topo@BACK=0.2,PAD=0.12:np'
PSA = os.environ.get('PSA', '-psa')                                   # 磨平時避開行人未來位置的版本（-psa＝0.80 m 內才管、-psa65、-psa50）
PPX = os.environ.get('PPX', '-pp')                                    # 全域路徑看行人的版本（-pp＝往前推 5 s；-ppT120F30＝推 12 s、他前方多擋 3 s）
D = collections.defaultdict(dict)


def load():
    """每個檔只取那一批裡有效的方法（v9_house 的新版那兩組受開關殘留影響，不用）。後面的檔覆蓋前面的。"""
    for f in ('v1', 'v3', 'v4', 'v7_house', 'v7_n1', 'v8_house_zv', 'v9_house', 'v10_house', 'v10_n1', 'v11_house', 'v11_n1', 'v12_house', 'v12_n1', 'v12_drop', 'v13_house', 'v13_n1', 'v14_house', 'v14_n1', 'v15_house', 'v15_n1', 'v17_house', 'v17_n1', 'v18_house_nwk', 'v16_house_vy0', 'v16_n1_vy0'):
        if not os.path.exists(V + f + '.jsonl'):
            continue
        for x in open(V + f + '.jsonl'):
            r = json.loads(x)
            m = r.get('method')
            if not m or 'err' in r:
                continue
            if f == 'v8_house_zv' and '-zv' not in m or f == 'v9_house' and 'topo' in m and '-zv' not in m:
                continue
            D[(r['fam'], r['name'], r['seed'])][m] = r


def rows(fam, m, need=()):
    return {k: v[m] for k, v in D.items() if k[0] == fam and m in v and all(n in v for n in need)}


def ptx(p):
    """p 值的寫法。"""
    return '＜0.001' if p < 0.001 else f'{p:.3f}'


def mc(x, y):
    b, c = sum(i and not j for i, j in zip(x, y)), sum(j and not i for i, j in zip(x, y))
    n = b + c
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def wx(a, b):
    from scipy.stats import wilcoxon
    d = np.asarray(a, float) - np.asarray(b, float)
    return wilcoxon(d).pvalue if len(d) >= 5 and np.any(d) else 1.0


def dt(A, B, ks):
    i = [k for k in ks if A[k]['ok'] and B[k]['ok']]
    d = np.array([A[k]['T'] - B[k]['T'] for k in i])
    if not len(d):
        return None
    g = np.random.default_rng(0)
    lo, hi = np.percentile([d[g.integers(0, len(d), len(d))].mean() for _ in range(4000)], [2.5, 97.5])
    return d.mean(), lo, hi, wx([A[k]['T'] for k in i], [B[k]['T'] for k in i])


def star(p):
    return '' if p >= 0.05 else '＊' if p >= 0.01 else '＊＊'


def table(fam, ms, base, cols=('到', '乾淨', '撞', 'ΔT', '停', '近', '離人', '晃', '急')):
    """ms＝[(顯示名稱, 方法名)]；base＝基準的方法名。只用每個方法都有的路線。"""
    ks = sorted(k for k, v in D.items() if k[0] == fam and all(m in v for _, m in ms) and base in v)
    if not ks:
        have = {m: len(rows(fam, m)) for _, m in ms}
        print(f'（{fam} 還沒齊：{have}）\n')
        return
    H = dict(到='走到終點', 乾淨='乾淨到達', 撞='撞到人（車主動撞）', ΔT='時間差 s', 停='走走停停 s', 近='離人不到 0.2 m 的時間 s', 離人='離人最近 中位／最小 m', 晃='左右來回 次', 急='加速度起伏')
    print(f'{len(ks)} 條路線\n\n| 做法 | ' + ' | '.join(H[c] for c in cols) + ' |\n|---|' + '---|' * len(cols))
    B = {k: D[k][base] for k in ks}
    for nm, m in ms:
        A = {k: D[k][m] for k in ks}
        f = lambda n: float(np.mean([r.get(n) or 0 for r in A.values()]))   # noqa: E731
        c = []
        for x in cols:
            pw = lambda n: '' if m == base else star(wx([A[k].get(n) or 0 for k in ks], [B[k].get(n) or 0 for k in ks]))   # noqa: E731
            if x == '到':
                c.append(str(sum(r['ok'] for r in A.values())))
            elif x == '乾淨':
                c.append(str(sum(r['clean'] for r in A.values())) + ('' if m == base else star(mc([A[k]['clean'] for k in ks], [B[k]['clean'] for k in ks]))))
            elif x == '撞':
                c.append(f"{sum(r['hit_dyn'] > 0 for r in A.values())}（{sum(r['hit_act'] > 0 for r in A.values())}）")
            elif x == 'ΔT':
                q = dt(A, B, ks)
                c.append('基準' if m == base else '—' if q is None else f'{q[0]:+.1f}{star(q[3])}')
            elif x == '停':
                c.append(f"{f('stop'):.1f}{pw('stop')}")
            elif x == '近':
                c.append(f"{f('near'):.1f}{pw('near')}")
            elif x == '離人':
                z = [r['clr_dyn'] for r in A.values()]
                c.append(f'{np.median(z):.2f}／{min(z):.2f}')
            elif x == '晃':
                c.append(f"{f('vyrev'):.0f}{pw('vyrev')}" if all('vyrev' in r for r in A.values()) else '—')
            elif x == '急':
                c.append(f"{f('acc'):.3f}{pw('acc')}" if all('acc' in r for r in A.values()) else '—')
        print(f'| {nm} | ' + ' | '.join(c) + ' |')
    print('\n＊ p＜0.05，＊＊ p＜0.01（跟第一列成對比）\n')


def pred(fam, nm, a, z):
    """有預測（a）對沒預測（z）：從人面前／背後過（車穿過行人的行進線，表面 1 m 內）、離人、時間。"""
    ks = sorted(k for k, v in D.items() if k[0] == fam and a in v and z in v and 'xev' in v[a] and 'xev' in v[z])
    if len(ks) < 10:
        print(f'（{nm}：還沒有，{len(ks)} 條）\n')
        return
    A, Z = {k: D[k][a] for k in ks}, {k: D[k][z] for k in ks}
    n = lambda R, w, d: [sum(1 for e in R[k]['xev'] if e[1] == w and e[2] < d) for k in ks]   # noqa: E731
    print(f'{nm}，{len(ks)} 條路線\n\n| | 沒有預測 | 有預測 | p |\n|---|---|---|---|')
    for lb, w, d in (('從人面前不到 0.5 m 切過去（次）', 1, 0.5), ('從人面前 1 m 內過（次）', 1, 1.0), ('從人背後 1 m 內過（次）', 0, 1.0)):
        x, y = n(Z, w, d), n(A, w, d)
        print(f'| {lb} | {sum(x)} | {sum(y)} | {ptx(mc([i > 0 for i in x], [i > 0 for i in y]))} |')   # p：逐路線比「有沒有發生」
    x, y = [Z[k]['clr_dyn'] for k in ks], [A[k]['clr_dyn'] for k in ks]
    print(f'| 離人最近 中位／最小 m | {np.median(x):.2f}／{min(x):.2f} | {np.median(y):.2f}／{min(y):.2f} | {ptx(wx(x, y))} |')
    x, y = [Z[k]['near'] for k in ks], [A[k]['near'] for k in ks]
    print(f'| 離人不到 0.2 m 的時間 s | {np.mean(x):.2f} | {np.mean(y):.2f} | {ptx(wx(x, y))} |')
    for lb, q in (('走到終點', 'ok'), ('乾淨到達', 'clean'), ('撞到人', 'hit_dyn')):
        x, y = [Z[k][q] for k in ks], [A[k][q] for k in ks]
        print(f'| {lb} | {sum(x)} | {sum(y)} | {ptx(mc([bool(i) for i in x], [bool(i) for i in y]))} |')
    q = dt(Z, A, ks)
    print(f'| 到達時間 s | {q[0]:+.1f}（{q[1]:+.1f}～{q[2]:+.1f}） | 基準 | {ptx(q[3])} |\n')


def flip(fam, m):
    """照選的（鎖住）對 改走另一邊（鎖住）：只差「哪一邊」。"""
    a, z = m + '-keep', m + '-flip'
    al = [k for k, v in D.items() if k[0] == fam and a in v and z in v]
    ks = sorted(k for k in al if (D[k][z].get('fst') or {}).get('id') is not None)   # id 是 None＝整條路都沒遇到需要選邊的情況
    if not ks:
        print(f'（選邊 {fam}：還沒有）\n')
        return
    no = [k for k in ks if (D[k][z].get('fst') or {}).get('ok') is False]
    ks = [k for k in ks if k not in no]
    w = l = e = 0
    d = []
    for k in ks:
        A, Z = D[k][a], D[k][z]
        s = (A['clean'] > Z['clean']) - (A['clean'] < Z['clean'])
        if s == 0 and A['ok'] and Z['ok']:
            d.append(Z['T'] - A['T'])
            s = (d[-1] > 1.0) - (d[-1] < -1.0)
        w, l, e = w + (s > 0), l + (s < 0), e + (s == 0)
    n = w + l
    p = 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, i) for i in range(min(w, l) + 1)) / 2 ** n)
    best = np.mean([min(D[k][a]['T'], D[k][z]['T']) - D[k][a]['T'] for k in ks if D[k][a]['ok'] and D[k][z]['ok']])
    print(f'選邊 {fam}：{len(al)} 條裡 {len(al) - len(ks) - len(no)} 條沒遇到需要選邊的情況、{len(no)} 條另一邊走不通；兩邊都走得通 {len(ks)} 條，照選的比較好 {w}、差不多 {e}、比較差 {l}（p={p:.3f}）；改走另一邊平均慢 {np.mean(d):+.1f} s；每次都選對最多再快 {-best:.1f} s\n')


def main():
    load()
    w = sys.argv[1] if len(sys.argv) > 1 else 'all'
    if w == 'keys':
        for (f, m), n in sorted(collections.Counter((k[0], m) for k, v in D.items() for m in v).items()):
            print(f, m, n)
        print(sorted(next(iter(D.values())).popitem()[1].keys()))
        return
    if w in ('steps', 'all'):
        print('### 一步一步加：難路線')
        table('n1', [('你原本的', 'old'), ('＋縮小 Shield', 'old-sha60-shz0'), ('＋先分走法', T + '-sha60-shz0'), ('＋用掃描輪廓估行人', T + '-sha60-shz0-sp'), ('＋全域路徑看行人的未來位置', T + '-sha60-shz0-sp-pp'),
                     ('＋路徑磨平', T + '-psm40-pst-sha60-shz0-sp-pp'), ('＋不從行人前面搶過（最後版）', T + '-psm40-pst' + PSA + '-sha60-shz0-sp' + PPX)], 'old')
        print('### 一步一步加：住宅')
        table('house', [('你原本的', 'old'), ('縮小 Shield＋先分走法＋掃描估行人', NP + '-sha60-shz0-sp'), ('＋全域路徑看行人的未來位置', NP + '-sha60-shz0-sp-pp'), ('＋路徑磨平', NP + '-psm40-pst-sha60-shz0-sp-pp'), ('＋不從行人前面搶過（最後版）', NP + '-psm40-pst' + PSA + '-sha60-shz0-sp' + PPX)], 'old')
    if w in ('near', 'all'):
        print('### 離牆限速：原規則（只看距離）對看方向：住宅')
        table('house', [('你原本的＋原限速規則', 'old-nv'), ('你原本的＋看方向', 'old-nd'), ('建議的＋原限速規則', NP + '-psm40-pst-nv-sha60-shz0-sp-pp'), ('建議的＋原規則＋往空處靠', NP + '-psm40-pst-pw-nv-sha60-shz0-sp-pp'),
                        ('建議的＋看方向', NP + '-psm40-pst-nd-sha60-shz0-sp-pp'), ('建議的＋看方向＋往空處靠', NP + '-psm40-pst-pw-nd-sha60-shz0-sp-pp'), ('最後版（看方向＋不從行人前面搶過）', NP + '-psm40-pst' + PSA + '-nd-sha60-shz0-sp' + PPX)], 'old-nv')
        print('### 只差限速規則（建議的版本）')
        table('house', [('原規則', NP + '-psm40-pst-nv-sha60-shz0-sp-pp'), ('看方向', NP + '-psm40-pst-nd-sha60-shz0-sp-pp')], NP + '-psm40-pst-nv-sha60-shz0-sp-pp')
    if w in ('rob', 'all'):
        for ttl, fam, h in (('難路線', 'n1', T + '-psm40-pst' + PSA), ('住宅', 'house', NP + '-psm40-pst' + PSA + '-nd')):
            print('### 只差規劃器的車半徑：' + ttl)
            table(fam, [('0.33 m（現在的）', h + '-sha60-shz0-sp' + PPX), ('0.40 m', h + '-rob40-sha60-shz0-sp' + PPX)], h + '-sha60-shz0-sp' + PPX)
    if w in ('wide', 'all'):
        print('### 加上完整任務的規則（離牆、家具太近要限速）：住宅')
        table('house', [('你原本的', 'old-nv'), ('建議的，路線只磨平', NP + '-psm40-pst-nv-sha60-shz0-sp-pp'), ('建議的，路線磨平＋往空處靠', NP + '-psm40-pst-pw-nv-sha60-shz0-sp-pp')], 'old-nv')
        for fam, m in (('house', NP), ('n1', T)):
            print(f'### 只差「往空處靠」：{fam}（有限速規則）')
            table(fam, [('只磨平', m + '-psm40-pst-nv-sha60-shz0-sp-pp'), ('磨平＋往空處靠', m + '-psm40-pst-pw-nv-sha60-shz0-sp-pp')], m + '-psm40-pst-nv-sha60-shz0-sp-pp')
    X = '-psm40-pst-sha60-shz0-sp-pp'
    if w in ('methods', 'all'):
        for fam, n in (('n1', ''), ('house', ':np')):
            print(f'### 只換「怎麼選走法」：{fam}')
            table(fam, [('你原本的那一層', 'old' + X), ('不做會車（只有 CBF）', 'none' + X), ('速度障礙', 'vo' + n + X), ('取樣（MPPI）', f'mppi@BACK=0.5,PAD=0.12{n}' + X), ('格點（DP）', f'dp@BACK=0.2,PAD=0.12{n}' + X),
                        ('先分走法（建議）', T + n + X)], 'old' + X)
    if w in ('need', 'all'):
        print('### 建議組合一次拿掉一樣：難路線')
        table('n1', [('全部都開', T + X), ('拿掉 CBF', T + '-nocbf-psm40-pst-sha60-shz0-sp-pp'), ('拿掉 Shield', T + '-nosh-psm40-pst-sp-pp'), ('兩個都拿掉', T + '-nocbf-nosh-psm40-pst-sp-pp'), ('Shield 用原本的寬度', T + '-psm40-pst-sp-pp')], T + X)
    if w in ('drop', 'all'):
        print('### 追蹤器每隔 6–12 秒看漏 2 秒：難路線')
        Z = '-psm40-pst-drop20'
        table('n1', [('全部都開', T + Z + '-sha60-shz0-sp-pp'), ('拿掉 Shield', T + '-nosh' + Z + '-sp-pp'), ('拿掉 CBF', T + '-nocbf' + Z + '-sha60-shz0-sp-pp'), ('兩個都拿掉', T + '-nocbf-nosh' + Z + '-sp-pp')], T + Z + '-sha60-shz0-sp-pp')
    if w in ('pred', 'all'):
        for fam, n in (('house', ':np'), ('n1', '')):
            print(f'### 有沒有預測行人：{fam}')
            fa, fz = T + n + '-psm40-pst' + PSA + '-sha60-shz0-sp' + PPX, T + n + '-zv-psm40-pst' + PSA + '-sha60-shz0-sp' + PPX
            new = ('最後版', fa, fz) if len(rows(fam, fa, (fz,))) >= 100 else ('建議的版本（磨平前）', T + n + '-sha60-shz0-sp-pp', T + n + '-zv-sha60-shz0-sp-pp')
            for nm, a_, z in (new, ('你原本的', 'old', 'old-zv')):
                pred(fam, nm, a_, z)
    if w in ('flip', 'all'):
        for fam, n in (('house', ':np'), ('n1', '')):
            flip(fam, T + n + '-sha60-shz0-sp-pp')


if __name__ == '__main__':
    main()
