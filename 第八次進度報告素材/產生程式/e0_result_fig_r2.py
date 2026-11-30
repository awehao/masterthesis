#!/usr/bin/env python3
"""E0 住宅完整任務結果圖 r2（M／S／H 三策略）：
左＝整趟時間（每格取首次完整成功；點＝種子），右＝每次嘗試的結果分類（成功／控制相關失敗／系統失敗）。
資料：evaluation/results/e0/runs.csv（＋格局 A 無行人 M／S 沿用 W1）。輸出：第八次進度報告素材/規格/E0_住宅完整任務_結果圖_r2.png"""
import json
import os
import sys
from collections import Counter
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'evaluation'))
import e0_summary as E                                                # noqa: E402

for f in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',):
    if os.path.exists(f):
        font_manager.fontManager.addfont(f)
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

ST = [('M', 'M 移動中操作（WB-MPC）', '#2a6fbb'), ('H', 'H Holistic＋MotM 架構', '#c2562f'), ('S', 'S 嚴格停車操作（WB-MPC）', '#b8862b')]
CONDS = [('A', 'N', '格局 A\n無行人'), ('A', 'W', '格局 A\n有行人'), ('B', 'N', '格局 B\n無行人'), ('B', 'W', '格局 B\n有行人')]
SYS_STOPS = {'drawer_marker_unreachable': False}


def outcome(r):
    """成功／控制相關失敗（任務失敗，含淨空核對、接近逾時、夾持）／系統失敗（Isaac 啟動卡住、例外、時序 not_ready、導航規劃空路徑）。"""
    if r['verdict'] == 'OK':
        return 'ok'
    n = r['run']
    D = ROOT / 'evaluation' / 'runs' / f'm8house_d2_unified_{n}'
    o = ROOT / 'mission' / 'logs' / f'isaac_{n}.out'
    rc = (o.read_text(errors='ignore').strip().splitlines() or [''])[-1] if o.exists() else ''
    if rc in ('rc=71', 'rc=72'):
        return 'sys'
    try:
        d = json.loads((D / 'd2_d2w.json').read_text())
    except Exception:                                                 # noqa: BLE001
        return 'sys'
    if (d.get('aborted') or {}).get('why') == 'exception':
        return 'sys'
    st = (d.get('wg') or {}).get('stop')
    if st:
        return 'task'
    v = str(r['verdict'])
    if 'unknown' in v:                                                 # 導航全域規劃空路徑卡到模擬上限（H 未接手或與控制器無關）
        return 'sys'
    wl = (D / 'world.log').read_text(errors='ignore') if (D / 'world.log').exists() else ''
    if 'not_ready' in wl and 'pick_stop' not in wl:
        return 'sys'
    return 'task'                                                     # 其餘有停止原因的任務失敗（筆搆不到、底盤碰撞、夾持超力…）


def main():
    rows = E.load()
    ok, att = E.pick_ok(rows)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(16, 6.2), gridspec_kw=dict(width_ratios=[1.15, 1]))
    xs = np.arange(len(CONDS))
    off = {'M': -0.24, 'H': 0.0, 'S': 0.24}
    rng = np.random.default_rng(0)
    for st, lab, col in ST:
        for i, (lay, tr, _) in enumerate(CONDS):
            v = [ok[(st, lay, tr, k)]['mission_s'] for k in range(1, 11) if (st, lay, tr, k) in ok]
            if not v:
                continue
            x = xs[i] + off[st] + rng.uniform(-0.05, 0.05, len(v))
            a1.scatter(x, v, s=22, color=col, zorder=3, label=lab if i == 0 else None, edgecolors='white', linewidths=0.6)
            m = float(np.mean(v))
            a1.plot([xs[i] + off[st] - 0.09, xs[i] + off[st] + 0.09], [m, m], color=col, lw=2.2, zorder=4)
            a1.text(xs[i] + off[st], max(v) + 2.5, f'{m:.0f}' + ('' if len(v) == 10 else f'\n({len(v)}/10)'), ha='center', va='bottom', fontsize=9, color='#333')
    a1.set_xticks(xs, [c[2] for c in CONDS])
    a1.set_ylabel('整趟時間 (s)')
    a1.set_title('整趟時間（每格首次完整成功；橫線＝平均）')
    a1.grid(axis='y', color='#e6e6e6', lw=0.8)
    a1.set_axisbelow(True)
    a1.legend(loc='upper left', frameon=True, fontsize=9)
    for s_ in ('top', 'right'):
        a1.spines[s_].set_visible(False)

    cols = dict(ok='#4c9a6a', task='#d9822b', sys='#a9b3bd')
    labs = dict(ok='完整成功', task='任務失敗（控制相關）', sys='系統失敗')
    w = 0.24
    for j, (st, _, _) in enumerate(ST):
        for i, (lay, tr, _) in enumerate(CONDS):
            rs = [r for r in rows if r['strategy'] == st and r['layout'] == lay and r['traffic'] == tr]
            c = Counter(outcome(r) for r in rs)
            x = xs[i] + (j - 1) * (w + 0.02)
            b = 0
            for k in ('ok', 'task', 'sys'):
                if c[k]:
                    a2.bar(x, c[k], w, bottom=b, color=cols[k], edgecolor='white', linewidth=1.0, label=labs[k] if (i == 0 and j == 0) else None)
                b += c[k]
            a2.text(x, b + 0.4, st, ha='center', va='bottom', fontsize=9, color='#333')
    a2.set_xticks(xs, [c[2] for c in CONDS])
    a2.set_ylabel('嘗試次數（每條件 10 格）')
    a2.set_title('每次嘗試的結果（失敗格同設定重跑，上限 6 次）')
    a2.grid(axis='y', color='#e6e6e6', lw=0.8)
    a2.set_axisbelow(True)
    h_, l_ = a2.get_legend_handles_labels()
    a2.legend(h_, l_, loc='upper left', fontsize=9)
    for s_ in ('top', 'right'):
        a2.spines[s_].set_visible(False)
    fig.tight_layout()
    out = ROOT / '第八次進度報告素材' / '規格' / 'E0_住宅完整任務_結果圖_r2.png'
    fig.savefig(out, dpi=200)
    print(out)


if __name__ == '__main__':
    main()
