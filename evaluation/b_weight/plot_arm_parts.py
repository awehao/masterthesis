#!/usr/bin/env python3
"""論文圖：抓抽屜把手前，手部高度差隨接近距離的變化（各種手臂補償配置，離線閉迴路模擬）。樣式同第四章的 build_figures.py。
用法：plot_arm_parts.py <軌跡資料夾> <情況編號> <輸出檔名（不含副檔名）>。軌跡由 TRAJ=<資料夾> arm_parts.sh one <編號> full,D,S,L 產生。"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                       # noqa: E402
import numpy as np                                                    # noqa: E402
from matplotlib import font_manager                                   # noqa: E402

FONT = '/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf'
font_manager.fontManager.addfont(FONT)
plt.rcParams.update({'font.family': [font_manager.FontProperties(fname=FONT).get_name(), 'DejaVu Sans'], 'font.size': 14, 'axes.labelsize': 14, 'xtick.labelsize': 12, 'ytick.labelsize': 12, 'legend.fontsize': 12,
                     'axes.unicode_minus': False, 'mathtext.fontset': 'stix', 'pdf.fonttype': 42, 'svg.fonttype': 'path', 'axes.spines.top': False, 'axes.spines.right': False, 'savefig.facecolor': 'white'})
M = [('full', '完整方法', '#245b88', '-', 2.4), ('L', '保留偏置，不含追蹤延遲', '#7b9790', '-', 1.8), ('S', '設定點模型，偏置為零', '#c18746', '-', 1.8), ('D', '直接積分', '#9a9a9a', '-', 1.8)]
GAP, LINE = 7.4, 14.0                                                 # 手指上下間隙；手指開始跨上把手時離抓取點的距離（mm）

d, i, out = sys.argv[1:4]
fig, ax = plt.subplots(figsize=(7.4, 3.9), layout='constrained')
ax.axhspan(-GAP, GAP, color='#e9eef2', zorder=0, lw=0)
ax.axvline(LINE, color='.55', lw=.9, ls=(0, (4, 3)), zorder=1)
for m, lab, c, ls, lw in M:
    Z = np.load(f'{d}/O_{i}_{m}.npy')                                 # t、離抓取點、側向、上下、底盤速度
    x, y = Z[:, 1], Z[:, 3]
    k = np.nonzero(x > 80.0)[0]                                       # 從最後一次離把手 80 mm 起畫
    k = 0 if not len(k) else k[-1] + 1
    ax.plot(x[k:], y[k:], color=c, ls=ls, lw=lw, label=lab, zorder=3)
    ax.plot(x[-1], y[-1], 'o', color=c, ms=6, mec='white', mew=1.2, zorder=4, clip_on=False)
ax.set(xlim=(80, -3), ylim=(-24, 11), xlabel='手部到抓取位置之距離（mm）', ylabel='手部高度差（mm）')
ax.set_yticks([-20, -10, 0, 10])
ax.text(78, GAP - .7, '手指可跨上把手之高度範圍', va='top', ha='left', fontsize=12, color='.35')
ax.text(LINE + 1, -23, '手指開始跨上把手', va='bottom', ha='right', fontsize=12, color='.35')
ax.grid(axis='y', color='.88', lw=.7); ax.set_axisbelow(True)
fig.legend(*ax.get_legend_handles_labels(), loc='upper center', bbox_to_anchor=(.5, -.01), ncols=2, frameon=False)
for e in ('png', 'pdf'):
    fig.savefig(f'{out}.{e}', dpi=260 if e == 'pdf' else 200, bbox_inches='tight', pad_inches=.10)
print(out)
