#!/usr/bin/env python3
"""避障比較報告：把 report_final.py 的表塞進範本裡的 {{名稱}}。用法：mk_report.py 範本.md 輸出.md
名稱：steps_n1 steps_house near methods_n1 methods_house need drop pred_house pred_n1 pred_old_house pred_old_n1 flip gz（Gazebo）"""
import contextlib
import io
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import report_final as RF                                             # noqa: E402

RF.load()
T, NP, X = RF.T, RF.NP, '-psm40-pst-pw-sha60-shz0-sp-pp'


def cap(f, *a, **k):
    b = io.StringIO()
    with contextlib.redirect_stdout(b):
        f(*a, **k)
    return b.getvalue().strip()


def sec(w, i=None):
    """report_final.py 某一節的輸出；i＝第幾個「### 」小節（去掉標題）。"""
    sv, sys.argv = sys.argv, ['x', w]
    s = cap(RF.main)
    sys.argv = sv
    if i is None:
        return s
    p = re.split(r'(?m)^### .*$', s)[1:]
    return p[i].strip()


def predpart(i, j):
    """有沒有預測：第 i 節（0 住宅、1 難路線）的第 j 張表（0 新版、1 原本的）。"""
    p = [q for q in re.split(r'(?m)^(?=.*條路線$)', sec('pred', i)) if '|' in q]
    return p[j].strip()


GZ = [('你原本的', 'A'), ('原本的＋縮小 Shield', 'AT'), ('不做會車＋縮小 Shield', 'NT'), ('格點＋縮小 Shield', 'T'), ('先分走法＋掃描估行人＋縮小 Shield', 'TS'), ('＋路徑看未來位置＋磨平（建議）', 'TPA'), ('建議的，但不預測行人', 'TPAZ'), ('建議的，規劃器換成 Theta*', 'TPT'),
      ('格點，拿掉 Shield', 'DSO'), ('格點，拿掉 CBF', 'TCO'), ('先分走法＋掃描，拿掉 CBF', 'TSCO'), ('不做會車、拿掉 CBF', 'NCO')]


def gz():
    """Gazebo：Howard 的 N2 20 條路線（gz_metrics.py 的輸出，各批合在一起；同一條路線成對比）。"""
    import glob
    import json
    import numpy as np
    have = set()
    for f in sorted(glob.glob(os.path.join(RF.E_ if hasattr(RF, 'E_') else os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), '後續研究/D_避障比較/data/gazebo_20路線_*.jsonl'))):
        for x in open(f, encoding='utf-8'):
            r = json.loads(x)
            RF.D[('gz', r['name'], r['seed'])][r['method']] = r
            have.add(r['method'])
    ms = [m for m in GZ if m[1] in have and sum(m[1] in v for k, v in RF.D.items() if k[0] == 'gz') >= 20]
    return cap(RF.table, 'gz', ms, 'A')



def vy0(fam):
    """側移有沒有用：同一條路線，可側移 對 鎖住側移（vy＝0）。新版、原版各一張。"""
    n = T if fam == 'n1' else NP
    a, z = n + '-psm40-pst' + RF.PSA + '-sha60-shz0-sp' + RF.PPX, n + '-psm40-pst' + RF.PSA + '-sha60-shz0-sp' + RF.PPX + '-vy0'
    return '新版：\n\n' + cap(RF.table, fam, [('可側移', a), ('鎖住側移', z)], a) + '\n\n你原本的：\n\n' + cap(RF.table, fam, [('可側移', 'old'), ('鎖住側移', 'old-vy0')], 'old')


def odom():
    """定位誤差：里程計＝真值（TPA）、輪子＋IMU（TPAI）、只有輪子（TPAW）；同一條路線成對比時間。"""
    import numpy as np
    gz()
    R = {k: v for k, v in RF.D.items() if k[0] == 'gz' and all(m in v for m in ('TPA', 'TPAI', 'TPAW'))}
    if not R:
        return '（定位誤差：還沒有資料）'
    o = ['%d 條路線' % len(R), '', '| 里程計 | 走到終點 | 乾淨到達 | 撞到人（車主動撞） | 時間差 s | 位置誤差 平常／最差 5% m | 車頭誤差 平常／最差 5% 度 |', '|---|---|---|---|---|---|---|']
    for nm, m in (('真值（目前的做法）', 'TPA'), ('輪子＋IMU', 'TPAI'), ('只有輪子', 'TPAW')):
        A = {k: v[m] for k, v in R.items()}
        q = None if m == 'TPA' else RF.dt(A, {k: v['TPA'] for k, v in R.items()}, list(R))
        L = [(r['loc50'], r['loc95'], r['yaw50'], r['yaw95']) for r in A.values() if r.get('loc50') is not None]
        l_ = np.median(L, 0) if L else None
        o.append(f"| {nm} | {sum(r['ok'] for r in A.values())} | {sum(r['clean'] for r in A.values())} | {sum(r['hit_dyn'] > 0 for r in A.values())}（{sum(r['hit_act'] > 0 for r in A.values())}） | "
                 + ('基準' if q is None else f'{q[0]:+.1f}{RF.star(q[3])}') + ' | ' + ('—｜—' if l_ is None else f'{l_[0]:.2f}／{l_[1]:.2f} | {l_[2]:.1f}／{l_[3]:.1f}') + ' |')
    return '\n'.join(o)


def gz_theta():
    """全域規劃器：Smac 2D（TPA）對 Theta*（TPT），其他都一樣；Gazebo 20 條，用的是 Nav2 本身的規劃器。"""
    gz()
    if sum('TPT' in v and 'TPA' in v for k, v in RF.D.items() if k[0] == 'gz') < 10:
        return '（Theta*：還沒有資料）'
    return cap(RF.table, 'gz', [('Smac 2D（現在的）', 'TPA'), ('Theta*', 'TPT')], 'TPA')


def nwk():
    """把行人拿掉再跑一次：行人總共讓每條路線多花幾秒＝再好的規劃器最多能省的上限。"""
    import numpy as np
    f = NP + '-psm40-pst' + RF.PSA + '-nd-sha60-shz0-sp' + RF.PPX
    o = ['| | 有行人 每條 s | 沒有行人 每條 s | 行人讓車多花 s |', '|---|---|---|---|']
    n = 0
    for nm, a, z in (('你原本的', 'old-nv', 'old-nv-nwk'), ('最後版', f, f + '-nwk')):
        K = [v for k, v in RF.D.items() if k[0] == 'house' and a in v and z in v and v[a]['ok'] and v[z]['ok']]
        if not K:
            return '（沒有行人的對照：還沒有資料）'
        A, Z = np.array([v[a]['T'] for v in K]), np.array([v[z]['T'] for v in K])
        d, r = A - Z, np.random.default_rng(0)
        ci = np.percentile([r.choice(d, len(d)).mean() for _ in range(4000)], [2.5, 97.5])
        n = len(K)
        o.append(f'| {nm} | {A.mean():.1f} | {Z.mean():.1f} | {d.mean():.1f}（{ci[0]:.1f}～{ci[1]:.1f}） |')
    return f'{n} 條住宅路線\n\n' + '\n'.join(o)


def tp_dev():
    """有時間的局部規劃（原型，scratch 的 plan_time）對 最後版；開發路線 401–440。"""
    import collections
    import json
    import numpy as np
    D = collections.defaultdict(dict)
    for f in ('dev_front_house', 'dev_tp_house'):
        for x in open(RF.V + f + '.jsonl'):
            r = json.loads(x)
            if r.get('fam') == 'house' and 'err' not in r and '-ppT120F30' in r['method'] and (f == 'dev_tp_house' or r['method'].endswith('-ppT120F30')):
                D[(r['name'], r['seed'])][r['method'].split('-ppT120F30')[-1]] = r
    M = [('', '最後版（Smac 2D＋行人未來位置）'), ('-tp', '把時間也算進去的規劃'), ('-nwk', '最後版，但路上沒有行人')]
    K = [k for k, v in D.items() if all(m in v for m, _ in M)]
    if not K:
        return '（有時間的規劃：還沒有資料）'
    g = lambda m, q: np.array([D[k][m][q] for k in K], float)         # noqa: E731
    o = [f'{len(K)} 條路線，全部走到、沒碰到東西' if all(D[k][m]['clean'] for k in K for m, _ in M) else f'{len(K)} 條路線', '', '| 規劃 | 每條時間 s | 時間差 s | 離人最近 中位／最小 m | 從人面前 1 m 內過（次） | 左右來回（次） |', '|---|---|---|---|---|---|']
    for m, nm in M:
        c, s = g(m, 'clr_dyn'), (lambda q: '' if m == '' else RF.star(RF.wx(list(g('', q)), list(g(m, q)))))   # noqa: B023
        o.append(f"| {nm} | {g(m, 'T').mean():.1f} | " + ('基準' if m == '' else f"{(g(m, 'T') - g('', 'T')).mean():+.1f}{s('T')}") + ' | ' + ('—' if m == '-nwk' else f"{np.median(c):.2f}／{c.min():.2f}{s('clr_dyn')}")
                 + ' | ' + ('—' if m == '-nwk' else str(sum(1 for k in K for e in D[k][m]['xev'] if e[1] == 1 and e[2] < 1.0))) + f" | {g(m, 'vyrev').mean():.1f}{s('vyrev')} |")
    return '\n'.join(o)


def front_dev():
    """開發路線（住宅 401–440）：往前推幾秒 × 前方多擋幾秒。檔案：dev_psa_house（現在的）、dev_front_house。"""
    import collections
    import json
    import numpy as np
    D = collections.defaultdict(dict)
    for f in ('dev_psa_house', 'dev_front_house'):
        for x in open(RF.V + f + '.jsonl'):
            r = json.loads(x)
            if r.get('fam') == 'house' and 'err' not in r and '-psa50-nd-' in r['method'] and '-rob' not in r['method']:
                D[(r['name'], r['seed'])][r['method'].split('-sp-')[-1]] = r
    M = [('pp', '5 秒（原本）', '不多擋'), ('ppT120', '12 秒', '不多擋'), ('ppT50F30', '5 秒', '3 秒'), ('ppT80F30', '8 秒', '3 秒'), ('ppT120F15', '12 秒', '1.5 秒'), ('ppT120F30', '**12 秒**', '**3 秒**'), ('ppT120F45', '12 秒', '4.5 秒')]
    K = [k for k, v in D.items() if all(m in v for m, _, _ in M)]
    o = [f'{len(K)} 條路線', '', '| 往前推 | 前方多擋 | 從人面前 1 m 內過（次） | 從人背後 1 m 內過（次） | 每條時間 s | 離人不到 0.2 m 的路線 | 最近的一條 m | 左右來回（次） |', '|---|---|---|---|---|---|---|---|']
    c = lambda m, w: sum(1 for k in K for e in D[k][m]['xev'] if e[1] == w and e[2] < 1.0)   # noqa: E731
    g = lambda m, q: np.array([D[k][m][q] for k in K], float)         # noqa: E731
    s = lambda m, q: '' if m == 'pp' or not np.any(g(m, q) != g('pp', q)) else RF.star(RF.wx(list(g('pp', q)), list(g(m, q))))   # noqa: E731
    for m, a, b in M:
        d = g(m, 'clr_dyn')
        o.append(f"| {a} | {b} | {c(m, 1)} | {c(m, 0)} | " + ('基準' if m == 'pp' else f"{(g(m, 'T') - g('pp', 'T')).mean():+.1f}{s(m, 'T')}") + f" | {(d < 0.2).sum()} | {d.min():.2f} | {g(m, 'vyrev').mean():.1f}{s(m, 'vyrev')} |")
    return '\n'.join(o)


def isaac_ab():
    """完整任務 Isaac：原本對新版（兩個格局合起來一張表，再各列一行）。"""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'b_weight'))
    import isaac_cmp as IC
    import numpy as np
    C = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), '後續研究', 'C_順暢與成功率')
    fs = [(n, os.path.join(C, d, 'isaac.jsonl')) for n, d in (('A', 'isaac_1225'), ('B', 'isaac_1226_格局B'))]
    fs = [(n, f) for n, f in fs if os.path.exists(f) and '"group": "C16",' in open(f).read()]
    o = [IC.md([f for _, f in fs])]
    if len(fs) > 1:
        o += ['', '分開看：', '', '| 格局 | 原本成功 | 新版成功 | 到關好門 s | 離行人最近 m |', '|---|---|---|---|---|']
        for n, f in fs:
            G, _ = IC.load([f])
            A, B = G['O'], G['C16']
            ks = [k for k in A if k in B]
            kk = [k for k in ks if IC.ok(A[k]) and IC.ok(B[k])]
            m = lambda V, q: np.mean([V[k][q] for k in kk])          # noqa: E731
            o.append('| %s | %d／%d | %d／%d | %.1f → %.1f | %.2f → %.2f |' % (n, sum(IC.ok(A[k]) for k in ks), len(ks), sum(IC.ok(B[k]) for k in ks), len(ks), m(A, 'T'), m(B, 'T'), m(A, 'clr'), m(B, 'clr')) if kk else '| %s | — | — | — | — |' % n)
    return '\n'.join(o)


G = dict(isaac_ab=isaac_ab, front_dev=front_dev, nwk=nwk, gz_theta=gz_theta, tp_dev=tp_dev, rob_n1=lambda: sec('rob', 0), rob_house=lambda: sec('rob', 1), vy0_n1=lambda: vy0('n1'), vy0_house=lambda: vy0('house'), odom=odom, gz=gz, steps_n1=lambda: sec('steps', 0), steps_house=lambda: sec('steps', 1), near=lambda: sec('near', 0), methods_n1=lambda: sec('methods', 0), methods_house=lambda: sec('methods', 1),
         need=lambda: sec('need', 0), drop=lambda: sec('drop', 0), pred_house=lambda: predpart(0, 0), pred_old_house=lambda: predpart(0, 1), pred_n1=lambda: predpart(1, 0), pred_old_n1=lambda: predpart(1, 1), flip=lambda: sec('flip'))
if __name__ == '__main__':
    t = open(sys.argv[1], encoding='utf-8').read()
    for n in sorted(set(re.findall(r'\{\{(\w+)\}\}', t))):
        if n in G:
            t = t.replace('{{%s}}' % n, G[n]())
        else:
            print('沒有這個名稱：', n)
    open(sys.argv[2], 'w', encoding='utf-8').write(t)
    print('寫好', sys.argv[2], len(t), '字')
