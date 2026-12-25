#!/usr/bin/env python3
"""避障報告的主圖：從原本的一步一步加到建議的，每步的乾淨到達條數與快幾秒（12/25）。數字直接從驗證資料算，跟 report_final.py 同一份。
用法：plot_steps.py <輸出.png>"""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                       # noqa: E402
import numpy as np                                                    # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import report_final as RF                                             # noqa: E402

T, NP = RF.T, RF.NP
HARD = [('原本的', 'old'), ('＋縮小 Shield', 'old-sha60-shz0'), ('＋先分走法', T + '-sha60-shz0'), ('＋用掃描估行人', T + '-sha60-shz0-sp'),
        ('＋路徑看行人的未來位置', T + '-sha60-shz0-sp-pp'), ('＋路徑磨平', T + '-psm40-pst-sha60-shz0-sp-pp'), ('＋不從行人前面搶過（最後版）', T + '-psm40-pst' + RF.PSA + '-sha60-shz0-sp' + RF.PPX)]
HOME = [('原本的', 'old'), ('＋前三項', NP + '-sha60-shz0-sp'), ('＋路徑看行人的未來位置', NP + '-sha60-shz0-sp-pp'), ('＋路徑磨平', NP + '-psm40-pst-sha60-shz0-sp-pp'), ('＋不從行人前面搶過（最後版）', NP + '-psm40-pst' + RF.PSA + '-sha60-shz0-sp' + RF.PPX)]
INK, SUB, GRID, BASE, MID, HOT = '#1f2328', '#5b6470', '#e3e6ea', '#8b95a1', '#a9c3e6', '#2a6fc9'


def data(fam, ms):
    ks = [k for k, v in RF.D.items() if k[0] == fam and all(m in v for _, m in ms)]
    B = {k: RF.D[k]['old'] for k in ks}
    cl, dt, sig = [], [], []
    for _, m in ms:
        A = {k: RF.D[k][m] for k in ks}
        cl.append(sum(bool(r['clean']) for r in A.values()))
        q = (0.0, 0, 0, 1.0) if m == 'old' else RF.dt(A, B, ks)
        dt.append(-q[0]); sig.append(q[3] < 0.05)
    return len(ks), cl, dt, sig


def panel(ax, names, val, fmt, title, sub, xmax, labels=True):
    y = np.arange(len(names))[::-1]
    col = [BASE] + [MID] * (len(names) - 2) + [HOT]
    ax.barh(y, val, height=0.56, color=col, zorder=3)
    for yi, v, t in zip(y, val, fmt):
        ax.text(v + xmax * 0.015, yi, t, va='center', ha='left', fontsize=11, color=INK, fontweight='bold' if yi == 0 else 'normal', zorder=4, bbox=dict(facecolor='white', edgecolor='none', pad=1.0))
    ax.set_yticks(y, names if labels else [''] * len(names), fontsize=11, color=INK)
    ax.set_xlim(0, xmax); ax.set_ylim(-0.6, len(names) - 0.4)
    ax.tick_params(length=0, labelsize=11); ax.tick_params(axis='x', labelsize=9.5, colors=SUB)
    ax.grid(axis='x', color=GRID, lw=0.8, zorder=0); ax.set_axisbelow(True)
    for s in ('top', 'right', 'bottom'):
        ax.spines[s].set_visible(False)
    ax.spines['left'].set_color(GRID)
    ax.set_title(title, loc='left', fontsize=12.5, color=INK, fontweight='bold', pad=24)
    ax.text(0, 1.025, sub, transform=ax.transAxes, fontsize=9.8, color=SUB, va='bottom')


def main(out):
    plt.rcParams['font.family'] = ['Noto Sans CJK TC', 'Noto Sans CJK HK', 'Noto Sans CJK JP', 'sans-serif']
    RF.load()
    n1, c1, d1, s1 = data('n1', HARD); n2, _, d2, s2 = data('house', HOME)
    f = lambda v, s: '基準' if v == 0 else '%.1f%s' % (v, '' if s else '（不顯著）')   # noqa: E731
    fig = plt.figure(figsize=(12.6, 7.8), dpi=170); g = fig.add_gridspec(2, 2, height_ratios=[7, 5], hspace=0.62, wspace=0.12, left=0.215, right=0.965, top=0.835, bottom=0.055)
    panel(fig.add_subplot(g[0, 0]), [n for n, _ in HARD], c1, [str(c) for c in c1], '難路線：乾淨到達幾條', '共 %d 條；走到終點，而且全程沒碰到任何東西' % n1, 132)
    panel(fig.add_subplot(g[0, 1]), [n for n, _ in HARD], d1, [f(*x) for x in zip(d1, s1)], '難路線：每條快幾秒', '只算兩邊都走到終點的', 13.5, labels=False)
    panel(fig.add_subplot(g[1, 0]), [n for n, _ in HOME], d2, [f(*x) for x in zip(d2, s2)], '住宅路線：每條快幾秒', '共 %d 條，每一版都全部乾淨到達' % n2, 13.5)
    ax = fig.add_subplot(g[1, 1]); ax.axis('off')
    ax.text(0.04, 0.98, '怎麼看', fontsize=12.5, color=INK, fontweight='bold', va='top')
    ax.text(0.04, 0.80, '離線對照台，全部是調參數時沒看過的路線。\n每一列是在上一列之上再加一樣。\n「＋前三項」＝縮小 Shield、先分走法、用掃描估行人。\nGMPC 和 CBF 都沒有改。', fontsize=11, color=SUB, va='top', linespacing=1.75)
    fig.text(0.012, 0.95, '避障改了六樣，走得更乾淨也更快', fontsize=16, color=INK, fontweight='bold')
    fig.savefig(out, facecolor='white'); print(out, c1, np.round(d1, 1), np.round(d2, 1), s1, s2)


if __name__ == '__main__':
    main(sys.argv[1])
