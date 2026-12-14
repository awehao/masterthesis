"""A2 台架圖：手臂到行人圓柱的最近淨空 vs 時間（有／無手臂避障）。"""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
font_manager.fontManager.addfont(FONT)
plt.rcParams['font.family'] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams['axes.unicode_minus'] = False
D = os.path.dirname(os.path.abspath(__file__))
fig, axs = plt.subplots(1, 2, figsize=(10, 3.6), sharey=True)
for ax, (sc, title) in zip(axs, [('side', '行人從側面走向伸出的夾爪（0.19 m/s）'), ('pass2', '行人沿車身經過、路線貼近底盤側面（0.19 m/s）')]):
    for mode, col, lab in [('off', '#D9822B', '無手臂避障'), ('cyl', '#2F6DB5', '手臂避障')]:
        A = np.load(os.path.join(D, f'bench_{sc}_0.19_{mode}_0.1.npy'))
        ax.plot(A[:, 0], A[:, 1], color=col, lw=2, label=lab)
        i = int(A[:, 1].argmin())
        ax.plot(A[i, 0], A[i, 1], 'o', ms=6, color=col, mec='white', mew=1.5)
        ax.annotate(f'{A[i, 1]:+.3f} m', (A[i, 0], A[i, 1]), textcoords='offset points', xytext=(10, -4 if mode == 'off' else 6), fontsize=9, color='#333')
    ax.axhline(0.0, color='#555', lw=1)
    ax.axhline(0.10, color='#999', lw=1, ls='--')
    ax.text(0.3, 0.105, '目標淨空 0.10 m', fontsize=8, color='#666', va='bottom')
    ax.text(0.3, -0.005, '接觸', fontsize=8, color='#444', va='top')
    ax.set_title(title, fontsize=10)
    ax.set_xlabel('時間 (s)')
    ax.grid(alpha=0.25)
    ax.set_ylim(-0.35, 0.8)
axs[0].set_ylabel('手臂到行人最近距離 (m)')
axs[0].legend(loc='upper right', fontsize=9, frameon=False)
fig.tight_layout()
fig.savefig(os.path.join(D, '..', '..', 'A2_台架_手臂淨空.png'), dpi=150)
