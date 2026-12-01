#!/usr/bin/env python3
"""H1 預測步數曲線結果圖 r1：
左＝每個 N 的嘗試結果分類（完整成功／各失敗位置；系統失敗另列）；
中＝已完成段的每拍計算時間 vs N（開門、取物：中位數實線、p95 虛線；50 ms＝實機控制週期）；
右＝抽屜放手後退開段的接觸力峰（每點一趟；40 N＝工程中止上限）。
資料：evaluation/results/h1/h1_curve.json（evaluation/h1_curve.py --json）。輸出：第八次進度報告素材/規格/H1_預測步數曲線_結果圖_r1.png"""
import json
import os
from collections import Counter
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/m8_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[2]
for f in ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',):
    if os.path.exists(f):
        font_manager.fontManager.addfont(f)
plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

NS = [1, 5, 10, 20]
INK, MUTED, GRID = '#2b2f36', '#6b7280', '#e6e6e6'
CAT = [('ok', '完整成功', '#3f8f5f'),
       ('insert', '門把插入被擋（停止尾段）', '#8a5cc2'),
       ('retreat', '抽屜放手退開失敗（不足／超力）', '#d9822b'),
       ('marker', '筆搆不到', '#c2562f'),
       ('other', '其他任務失敗', '#7c8a99')]


def cat_of(q):
    if q['ok']:
        return 'ok'
    w = str(q['why'])
    if 'INSERT' in w or 'candidate_stop' in w:
        return 'insert'
    if 'retreat' in w or 'gripper_force_over' in w:
        return 'retreat'
    if 'marker_unreachable' in w:
        return 'marker'
    return 'other'


def main():
    J = json.load(open(ROOT / 'evaluation' / 'results' / 'h1' / 'h1_curve.json'))
    C, PART = J['cells'], J['partial']
    sysrun = set(J.get('sys_runs', []))
    fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(17, 5.6), gridspec_kw=dict(width_ratios=[1.15, 1, 0.9]))

    # 左：嘗試結果分類（不含系統失敗）
    y = np.arange(len(NS))
    for i, n in enumerate(NS):
        runs = [q for q in C[str(n)]['per_run'] if q['run'] not in sysrun]
        cnt = Counter(cat_of(q) for q in runs)
        left = 0
        for k, lab, col in CAT:
            if cnt[k]:
                a1.barh(i, cnt[k], left=left, color=col, edgecolor='white', linewidth=1.2, height=0.62)
                a1.text(left + cnt[k] / 2, i, str(cnt[k]), ha='center', va='center', fontsize=9, color='white')
                left += cnt[k]
        ns_ = sum(1 for q in C[str(n)]['per_run'] if q['run'] in sysrun)
        a1.text(left + 0.3, i, f'有效 {len(runs)} 趟' + (f'（另系統失敗 {ns_}）' if ns_ else ''), va='center', fontsize=9, color=MUTED)
    a1.set_yticks(y, [f'N＝{n}' + ('（現行）' if n == 20 else '') for n in NS])
    a1.invert_yaxis()
    a1.set_xlabel('嘗試次數')
    a1.set_title('每次嘗試的結果（失敗位置）', color=INK)
    from matplotlib.patches import Patch
    a1.legend(handles=[Patch(facecolor=col, label=lab) for _, lab, col in CAT], loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=2, fontsize=8.5, frameon=False)
    a1.set_xlim(0, max(len(C[str(n)]['per_run']) for n in NS) + 6)
    for s_ in ('top', 'right'):
        a1.spines[s_].set_visible(False)
    a1.grid(axis='x', color=GRID, lw=0.8); a1.set_axisbelow(True)

    # 中：每拍計算時間 vs N（已完成段）
    for md, lab, col in (('open', '開門', '#2a6fbb'), ('pick', '取物（茶几、抽屜、筆、關門）', '#b8862b')):
        xs, p50, p95 = [], [], []
        for n in NS:
            v = PART[str(n)]['compute_mode'].get(md)
            if v and v['n'] >= 100:
                xs.append(n); p50.append(v['p50']); p95.append(v['p95'])
        a2.plot(xs, p50, '-o', color=col, lw=2, ms=6, label=f'{lab} 中位數')
        a2.plot(xs, p95, '--o', color=col, lw=1.6, ms=5, mfc='white', label=f'{lab} p95')
        a2.annotate(f'{p95[-1]:.0f}', (xs[-1], p95[-1]), textcoords='offset points', xytext=(6, 0), fontsize=8.5, color=INK, va='center')
        a2.annotate(f'{p50[-1]:.0f}', (xs[-1], p50[-1]), textcoords='offset points', xytext=(6, 0), fontsize=8.5, color=INK, va='center')
    a2.axhline(50, color=MUTED, lw=1, ls=':')
    a2.text(3.3, 51, '50 ms＝控制週期（20 Hz）', fontsize=8.5, color=MUTED, va='bottom')
    a2.set_xticks([5, 10, 20], ['5', '10', '20（現行）'])
    a2.set_xlim(3, 23)
    a2.text(3.3, 2, 'N＝1 在門把插入就停下，沒有開門／取物資料', fontsize=8.5, color=MUTED)
    a2.set_xlabel('預測步數 N（每步 0.05 s）')
    a2.set_ylabel('每拍計算時間 (ms)')
    a2.set_title('已完成段的每拍計算時間', color=INK)
    a2.set_ylim(0, 65)
    a2.legend(loc='upper left', fontsize=8.5, frameon=True)
    for s_ in ('top', 'right'):
        a2.spines[s_].set_visible(False)
    a2.grid(axis='y', color=GRID, lw=0.8); a2.set_axisbelow(True)

    # 右：退開段接觸力峰
    rng = np.random.default_rng(0)
    for i, n in enumerate([5, 10, 20]):
        v = [q['retreat']['contact_n_max'] for q in C[str(n)]['per_run']
             if q['run'] not in sysrun and q.get('retreat') and q['retreat'].get('contact_n_max') is not None]
        if not v:
            continue
        x = i + rng.uniform(-0.12, 0.12, len(v))
        a3.scatter(x, v, s=30, color='#d9822b' if n != 20 else '#3f8f5f', edgecolors='white', linewidths=0.6, zorder=3)
        a3.plot([i - 0.2, i + 0.2], [np.median(v)] * 2, color=INK, lw=2, zorder=4)
        a3.text(i, max(v) + 1.5, f'中位 {np.median(v):.1f} N\n(n={len(v)})', ha='center', va='bottom', fontsize=8.5, color=INK)
    a3.axhline(40, color='#b42318', lw=1, ls=':')
    a3.text(-0.4, 40.6, '40 N 工程中止上限', fontsize=8.5, color='#b42318', va='bottom')
    a3.set_xticks([0, 1, 2], ['N＝5', 'N＝10', 'N＝20（現行）'])
    a3.set_xlim(-0.5, 2.5)
    a3.set_ylim(0, 52)
    a3.set_ylabel('接觸力峰 (N)')
    a3.set_title('抽屜放手後退開：手指碰把手的力', color=INK)
    for s_ in ('top', 'right'):
        a3.spines[s_].set_visible(False)
    a3.grid(axis='y', color=GRID, lw=0.8); a3.set_axisbelow(True)

    fig.tight_layout()
    out = ROOT / '第八次進度報告素材' / '規格' / 'H1_預測步數曲線_結果圖_r1.png'
    fig.savefig(out, dpi=200)
    print(out)


if __name__ == '__main__':
    main()
