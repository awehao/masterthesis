"""同一條住宅路線、同一組行人：原方法與本次方法的行車軌跡。資料由 evaluation/avoid_bench/lockstep.py 重算（節點為實際程式）。
用法：圖_避讓軌跡.py <軌跡 pkl> <段名> <路線編號>"""
import sys
import pickle
import numpy as np
from 圖_共用 import plt, OUT, OLD, NEW, PED, INK, MUTE, WS
from matplotlib.patches import Circle, Polygon
sys.path.insert(0, WS + '/evaluation/avoid_bench')
import lockstep as L
name, seed = sys.argv[2], int(sys.argv[3])
D = pickle.load(open(sys.argv[1], 'rb'))
S = L.scenario('house', name, seed)
G = S['grid']
fig, AX = plt.subplots(2, 1, figsize=(9.6, 7.4), sharex=True)
fig.subplots_adjust(left=0.075, right=0.995, top=0.95, bottom=0.08, hspace=0.20)
# 圖面轉成「往右是世界 y、往上是世界 x」，跟第八次報告的平面圖同方向
occ = np.where(G.occ, 0.62, 1.0)
allx = np.concatenate([D[(name, seed, k)][1][:, 1] for k in ('old', 'new')])
ally = np.concatenate([D[(name, seed, k)][1][:, 2] for k in ('old', 'new')])
for ax, k, c, tl in zip(AX, ('old', 'new'), (OLD, NEW), ('原方法', '本次方法')):
    o, H = D[(name, seed, k)]
    ax.imshow(occ.T[::1], cmap='gray', vmin=0, vmax=1, origin='lower', extent=(G.oy, G.oy + G.H * G.res, G.ox, G.ox + G.W * G.res), interpolation='nearest') if False else None
    yy, xx = np.nonzero(G.occ)
    ax.imshow(np.where(G.occ, 0.62, 1.0).T, cmap='gray', vmin=0, vmax=1, origin='lower', extent=(G.oy, G.oy + G.H * G.res, G.ox, G.ox + G.W * G.res), interpolation='nearest', zorder=0)
    ax.plot(H[:, 2], H[:, 1], color=c, lw=3.0, zorder=3)
    i = int(np.argmin(H[:, 7])); t = H[i, 0]
    for kk, p, q, f in S['mov']:
        P = np.array([f(x)[0] for x in np.arange(max(t - 4, 0), t + 0.01, 0.25)])
        if P[-1][0] < allx.min() - 2.0 or P[-1][0] > allx.max() + 2.0 or P[-1][1] < ally.min() - 1.5 or P[-1][1] > ally.max() + 1.5:
            continue
        ax.plot(P[:, 1], P[:, 0], '--', color=PED, lw=2.0, zorder=2)
        ax.add_patch(Circle((P[-1][1], P[-1][0]), p, fc=PED, ec='w', lw=1.0, zorder=4))
    ax.add_patch(Circle((H[i, 2], H[i, 1]), L.R_ROB, fc=c, ec='w', lw=1.2, alpha=0.9, zorder=5))
    ax.plot(H[0, 2], H[0, 1], 'o', ms=9, mfc='w', mec=INK, mew=2, zorder=6)
    ax.plot(H[-1, 2], H[-1, 1], '*', ms=16, color=INK, zorder=6)
    ax.set_title(f'{tl}：{o["T"]:.0f} 秒、行走 {o["path"]:.1f} m、與動態障礙物最近 {o["clr_dyn"]:.2f} m', loc='left', fontsize=16, color=INK)
    ax.set_aspect('equal'); ax.set_xlim(ally.min() - 0.9, ally.max() + 0.9); ax.set_ylim(allx.min() - 0.9, allx.max() + 0.9)
    ax.set_ylabel('x (m)')
AX[1].set_xlabel('y (m)')
fig.savefig(OUT + f'避讓軌跡_{name}{seed}.png'); print(OUT + f'避讓軌跡_{name}{seed}.png')
