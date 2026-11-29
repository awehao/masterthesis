#!/usr/bin/env python3
"""W1（從完整住宅任務切段）彙整：w1_summary.py [--json out.json] [--png out.png]
逐趟：第八次進度報告素材/產生程式/seed_batch_analyze.analyze（判定、marks、各段時間 seg_s、底盤靜止中動手臂／邊走邊動手臂）。
操作段（marks 事件差；起始事件沒出現 ⇒「未嘗試」，不算失敗也不算成功）：
  開門（takeover→pass_start）、圓柱取放收納（pass_start→cyl_binned）、開抽屜＋取筆收納（→pen_binned）、關抽屜（→dr_closed）、回程開關門（→door_closed）。
比較：同空間、同種子 M（移動中操作）vs S（嚴格停車操作）各段時間（Wilcoxon）。
11/28 Howard「40 趟我要看到都是成功後的比較數據，失敗的沒意義」⇒ 每格（策略×空間×種子）取首次完整成功（verdict OK）那趟比較；
失敗趟由 run_w1_fill.sh 重跑補到成功（每格上限 3 次；11/28 21:00 Howard「希望可以跑到 40 趟成功」⇒ 上限改 6 次），嘗試次數另列揭露。--missing 列出還沒有成功趟的格。"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(WS, '第八次進度報告素材', '產生程式'))
import seed_batch_analyze as SA                                       # noqa: E402

OPS = [('takeover', 'pass_start', '開門'), ('pass_start', 'cyl_binned', '圓柱取放收納'), ('cyl_binned', 'pen_binned', '開抽屜＋取筆收納'),
       ('pen_binned', 'dr_closed', '關抽屜'), ('dr_closed', 'door_closed', '回程開關門')]   # (起始事件, 完成事件, 名稱)：段時間＝完成 − 起始（seed_batch_analyze marks）


def load_one(n, st, sp, k):
    """單趟：seed_batch_analyze 判定＋各操作段狀態與時間（W2 也用）。"""
    try:
        a = SA.analyze(n)
    except Exception as e:                                            # noqa: BLE001
        a = dict(verdict=f'分析失敗 {e!r}'[:60], marks={}, seg_s={})
    m = {k_: v for k_, v in (a.get('marks') or {}).items() if v is not None}
    ops = {}
    for ev0, ev1, lab in OPS:
        if ev0 not in m:
            ops[lab] = dict(state='未嘗試')
        elif ev1 in m:
            ops[lab] = dict(state='完成', t=round(float(m[ev1]) - float(m[ev0]), 2))
        else:
            ops[lab] = dict(state='失敗')
    return dict(run=n, strategy=st, space=sp, seed=k, verdict=a.get('verdict'), mission_s=a.get('mission_s'),
                still_arm_s=a.get('still_arm_s'), moving_arm_s=a.get('moving_arm_s'), ops=ops)


def load():
    return [load_one(int(r[0]), r[1], r[2], int(r[3])) for r in csv.reader(open(os.path.join(HERE, 'results', 'w1', 'runs.csv')))]


CELLS = [(st, sp) for sp in ('N', 'C') for st in ('M', 'S', 'H')]   # H＝Holistic 反應式全身 QP（11/29 起）


def pick_ok(rows):
    """每格（策略, 空間, 種子）取首次 OK 那趟；回傳 (成功趟列表, 嘗試次數 dict)。"""
    att, ok = {}, {}
    for r in sorted(rows, key=lambda r: r['run']):
        c = (r['strategy'], r['space'], r['seed'])
        att[c] = att.get(c, 0) + 1
        if r['verdict'] == 'OK' and c not in ok:
            ok[c] = r
    return list(ok.values()), att


def summarize(rows):
    from scipy.stats import wilcoxon
    ok_rows, att = pick_ok(rows)
    S = dict(attempts=dict(total=len(rows), ok_cells=len(ok_rows), cells=len(att),
                           extra_attempts={f'{c[0]}|{c[1]}|{c[2]}': n for c, n in att.items() if n > 1}))
    for sp in ('N', 'C'):
        for st in ('M', 'S', 'H'):
            x = [r for r in ok_rows if r['space'] == sp and r['strategy'] == st]
            if not x and not any(c[0] == st and c[1] == sp for c in att):
                continue
            S[f'{sp}|{st}'] = dict(n_ok=len(x), attempts=sum(n for c, n in att.items() if c[0] == st and c[1] == sp),
                                   mission_mean=round(float(np.mean([r['mission_s'] for r in x])), 1) if x else None,
                                   mission_sd=round(float(np.std([r['mission_s'] for r in x], ddof=1)), 1) if len(x) > 1 else None,
                                   ops={lab: round(float(np.mean([r['ops'][lab]['t'] for r in x if r['ops'][lab].get('t') is not None])), 1) if x else None for _, _, lab in OPS})
        for other, lab in [(o_, l_) for o_ in ('S', 'H') for l_ in ['整趟'] + [o[2] for o in OPS]]:   # 成對：同空間同種子、兩者都成功（M−S、M−H）
            d = []
            for k in sorted({r['seed'] for r in ok_rows if r['space'] == sp}):
                a_ = [r for r in ok_rows if r['space'] == sp and r['seed'] == k and r['strategy'] == 'M']
                b_ = [r for r in ok_rows if r['space'] == sp and r['seed'] == k and r['strategy'] == other]
                if a_ and b_:
                    ta = a_[0]['mission_s'] if lab == '整趟' else a_[0]['ops'][lab].get('t')
                    tb = b_[0]['mission_s'] if lab == '整趟' else b_[0]['ops'][lab].get('t')
                    if ta is not None and tb is not None:
                        d.append(ta - tb)
            o = dict(n=len(d))
            if d:
                o.update(mean=round(float(np.mean(d)), 1), median=round(float(np.median(d)), 1))
                if len(d) >= 6 and any(abs(v) > 1e-9 for v in d):
                    o['wilcoxon_p'] = round(float(wilcoxon(d).pvalue), 4)
            if o['n'] or other == 'S':
                S[f'paired|{sp}|{lab}|M_minus_{other}'] = o
    return S


def missing(rows, seeds=range(1, 11), max_att=6):
    """還沒有成功趟、且嘗試次數未達上限的格：印「策略 空間 種子 已試次數」。"""
    ok_rows, att = pick_ok(rows)
    have = {(r['strategy'], r['space'], r['seed']) for r in ok_rows}
    for k in seeds:
        for st, sp in CELLS:
            c = (st, sp, k)
            if c in att and c not in have and att[c] < max_att:
                print(st, sp, k, att[c])


def plot(rows, out):
    """左：整趟時間（每格首次成功，點＝種子，線連同種子 M–S）；中、右：一般／受限空間各段平均時間（柱）＋逐種子點。"""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.sans-serif'] = ['Noto Sans CJK TC', 'Noto Sans CJK JP', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    ok_rows, _ = pick_ok(rows)
    COL = dict(M='#2b6cb0', S='#b7791f'); LB = dict(M='M 移動中操作', S='S 嚴格停車操作'); SPN = dict(N='一般空間', C='受限空間')
    fig, ax = plt.subplots(1, 3, figsize=(18, 5.2), gridspec_kw=dict(width_ratios=[1, 1.6, 1.6]))
    for i, sp in enumerate(('N', 'C')):
        for k in range(1, 11):
            a_ = [r for r in ok_rows if r['space'] == sp and r['seed'] == k and r['strategy'] == 'M']
            b_ = [r for r in ok_rows if r['space'] == sp and r['seed'] == k and r['strategy'] == 'S']
            if a_ and b_:
                ax[0].plot([2 * i, 2 * i + 1], [a_[0]['mission_s'], b_[0]['mission_s']], color='#a0aec0', lw=0.8, zorder=1)
        for j, st in enumerate(('M', 'S')):
            v = [r['mission_s'] for r in ok_rows if r['space'] == sp and r['strategy'] == st]
            ax[0].scatter(np.full(len(v), 2 * i + j), v, s=22, color=COL[st], zorder=3, label=LB[st] if i == 0 else None)
            ax[0].text(2 * i + j, max(v) + 4, f'{np.mean(v):.1f}', ha='center', fontsize=9)
    ax[0].set_xticks([0.5, 2.5]); ax[0].set_xticklabels([SPN['N'], SPN['C']]); ax[0].set_xlim(-0.6, 3.6)
    ax[0].set_ylabel('完整任務時間（s）'); ax[0].set_title('整趟時間（同種子連線）', fontsize=11); ax[0].legend(fontsize=9, frameon=False, loc='center right')
    labs = [o[2] for o in OPS]
    for i, sp in enumerate(('N', 'C')):
        a = ax[1 + i]
        for j, st in enumerate(('M', 'S')):
            x = np.arange(len(labs)) + (j - 0.5) * 0.36
            vals = [[r['ops'][lab]['t'] for r in ok_rows if r['space'] == sp and r['strategy'] == st and r['ops'][lab].get('t') is not None] for lab in labs]
            a.bar(x, [np.mean(v) for v in vals], 0.34, color=COL[st], alpha=0.85, label=LB[st])
            for xi, v in zip(x, vals):
                a.scatter(np.full(len(v), xi) + np.random.default_rng(int(abs(xi) * 100)).uniform(-0.08, 0.08, len(v)), v, s=6, color='#1a202c', alpha=0.5, zorder=3)
        a.set_xticks(np.arange(len(labs))); a.set_xticklabels(labs, fontsize=9)
        a.set_ylabel('段時間（s）'); a.set_title(f'{SPN[sp]}：各段時間（柱＝平均，點＝種子）', fontsize=11)
        if i == 0:
            a.legend(fontsize=9, frameon=False)
    for a in ax:
        a.spines['top'].set_visible(False); a.spines['right'].set_visible(False); a.grid(axis='y', alpha=0.25)
    fig.tight_layout(); fig.savefig(out, dpi=130)


def main():
    rows = load()
    if '--missing' in sys.argv:
        missing(rows, max_att=int(sys.argv[sys.argv.index('--max-att') + 1]) if '--max-att' in sys.argv else 6)
        return
    for r in rows:
        print(r['run'], r['strategy'], r['space'], r['seed'], r['verdict'], r['mission_s'], {k: (v['state'] + (f" {v['t']}" if v.get('t') else '')) for k, v in r['ops'].items()})
    S = summarize(rows)
    for k, v in S.items():
        print(k, v)
    if '--json' in sys.argv:
        json.dump(dict(runs=rows, summary=S), open(sys.argv[sys.argv.index('--json') + 1], 'w'), ensure_ascii=False, indent=1)
    if '--png' in sys.argv:
        plot(rows, sys.argv[sys.argv.index('--png') + 1])


if __name__ == '__main__':
    main()
