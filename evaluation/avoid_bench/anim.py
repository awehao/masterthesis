#!/usr/bin/env python3
"""避障對照動畫：同一條路線、同一組行人，幾種做法並排（俯視、跟車）。資料是對照台重跑出來的（節點原始碼真的、世界是模擬的），不是 Gazebo 也不是 Isaac。
用法：anim.py --name n1_office --seed 19 --methods "old;dp@BACK=0.2" --labels "原本的;格點法" --t0 0 --t1 120 --speed 4 --out X.mp4 [--mod lockstep]"""
import argparse
import importlib
import math
import multiprocessing as mp
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def job(a):
    mod, fam, name, seed, m = a
    L = importlib.import_module(mod)
    import re
    k, kw = m, {}
    for sfx, v in (('-nocbf', 'none'), ('-cbfdyn', 'dyn'), ('-cbfsta', 'sta')):
        if sfx in k:
            k, kw['cbf'] = k.replace(sfx, ''), v
    if '-nosh' in k:
        k, kw['shield'] = k.replace('-nosh', ''), False
    for key, nm, sc in (('rob', 'rob', 100), ('sha', 'sha', 10), ('shz', 'sh0', 100), ('drop', 'drop', 10), ('loc', 'loc', 100)):
        q = re.search(rf'-{key}(\d+)', k)
        if q:
            k, kw[nm] = k.replace(q.group(0), ''), int(q.group(1)) / sc
    o, H, _, _ = L.run(fam, name, seed, k, trace=True, **kw)
    return o, H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fam', default='n1')
    ap.add_argument('--name', required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--methods', required=True)
    ap.add_argument('--labels', required=True)
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--t1', type=float, default=1e9)
    ap.add_argument('--speed', type=float, default=4.0)
    ap.add_argument('--win', type=float, default=3.2, help='跟車視野半寬 m；0＝整張地圖')
    ap.add_argument('--fps', type=int, default=20)
    ap.add_argument('--mod', default='lockstep')
    ap.add_argument('--title', default='')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    M, LB = a.methods.split(';'), a.labels.split(';')
    with mp.get_context('fork').Pool(len(M)) as P:
        R = P.map(job, [(a.mod, a.fam, a.name, a.seed, m) for m in M])
    L = importlib.import_module(a.mod)
    S = L.scenario(a.fam, a.name, a.seed)
    G = S['grid']
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon
    plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    n = len(M)
    fig, AX = plt.subplots(1, n, figsize=(5.0 * n, 5.9), dpi=90)
    AX = np.atleast_1d(AX)
    fig.subplots_adjust(left=0.035, right=0.99, top=0.83, bottom=0.085, wspace=0.12)
    fig.suptitle(a.title or f'{a.name} 路線 {a.seed}｜避障對照台重跑（{a.speed:g} 倍速，非 Gazebo／Isaac）', fontsize=13)
    fig.text(0.5, 0.008, '紫＝行人（不會讓路）　金＝地圖上沒有的障礙　灰＝地圖　綠星＝終點　｜　車：藍＝正常、橘＝離行人不到 0.2 m、紅＝碰到', ha='center', fontsize=9)
    ext = (G.ox, G.ox + G.W * G.res, G.oy, G.oy + G.H * G.res)
    art = []
    for ax, lb, (o, H) in zip(AX, LB, R):
        ax.imshow(np.where(G.occ, 0.55, 1.0), cmap='gray', vmin=0, vmax=1, extent=ext, origin='lower', interpolation='nearest')
        for k, x, y, p, q, yaw in S['unk']:
            if k == 'cyl':
                ax.add_patch(Circle((x, y), p, fc='#c9a227', ec='k', lw=0.6))
            else:
                c, s = math.cos(yaw), math.sin(yaw)
                ax.add_patch(Polygon([(x + c * u * p - s * v * q, y + s * u * p + c * v * q) for u, v in ((1, 1), (-1, 1), (-1, -1), (1, -1))], fc='#c9a227', ec='k', lw=0.6))
        ax.plot(*S['goal'], marker='*', ms=15, color='#2a9d3a', zorder=3)
        ped = []
        for k, p, q, f in S['mov']:
            c = f(0.0)[0]
            ped.append(ax.add_patch(Circle(c, p, fc='#8e44ad', ec='k', lw=0.6, alpha=0.85) if k == 'cyl' else Polygon([(c[0] + u * p, c[1] + v * q) for u, v in ((1, 1), (-1, 1), (-1, -1), (1, -1))], fc='#8e44ad', ec='k', lw=0.6, alpha=0.85)))
        tr, = ax.plot([], [], '-', color='#1f77b4', lw=1.6, zorder=2)
        rb = ax.add_patch(Circle((0, 0), L.R_ROB, fc='#1f77b4', ec='k', lw=0.8, alpha=0.75, zorder=4))
        hd, = ax.plot([], [], '-', color='w', lw=2.2, zorder=5)
        ax.set_aspect('equal')
        ax.tick_params(labelsize=8)
        tt = ax.set_title('', fontsize=11)
        art.append((ped, tr, rb, hd, tt, lb, o, H, [0]))
    tend = min(a.t1, max(H[-1, 0] for _, H in R))
    T = np.arange(max(a.t0, 1.0), tend + 1.0, a.speed / a.fps)
    fig.canvas.draw()
    w, h = fig.canvas.get_width_height()
    ff = subprocess.Popen(['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', f'{w}x{h}', '-r', str(a.fps), '-i', '-', '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', '-c:v', 'libx264', '-crf', '24', '-preset', 'veryfast',
                           '-pix_fmt', 'yuv420p', a.out], stdin=subprocess.PIPE)
    for t in T:
        for ax, (ped, tr, rb, hd, tt, lb, o, H, hit) in zip(AX, art):
            i = min(int(np.searchsorted(H[:, 0], t)), len(H) - 1)
            x, y, th = H[i, 1:4]
            tt_ = min(t, H[-1, 0])
            for pt, (k, p, q, f) in zip(ped, S['mov']):
                c = f(tt_)[0]
                if k == 'cyl':
                    pt.center = tuple(c)
                else:
                    pt.set_xy([(c[0] + u * p, c[1] + v * q) for u, v in ((1, 1), (-1, 1), (-1, -1), (1, -1))])
            tr.set_data(H[:i + 1, 1], H[:i + 1, 2])
            rb.center = (x, y)
            hd.set_data([x, x + 0.27 * math.cos(th)], [y, y + 0.27 * math.sin(th)])
            c = min(H[i, 7], H[i, 8])
            if c < 0:
                hit[0] = 1
            rb.set_facecolor('#d62728' if c < 0 else '#ff9f1c' if H[i, 7] < 0.2 else '#1f77b4')
            end = i == len(H) - 1
            st = ('到達' if o['ok'] else '沒到（逾時）') if end else f'車速 {math.hypot(H[i, 4], H[i, 5]):.2f} m/s'
            tt.set_text(f"{lb}\n{tt_:.0f} s　{st}　離行人 {H[i, 7]:.2f} m" + ('　曾碰撞' if hit[0] else ''))
            tt.set_color('#b00020' if hit[0] else 'k')
            if a.win > 0:
                ax.set_xlim(x - a.win, x + a.win)
                ax.set_ylim(y - a.win, y + a.win)
        fig.canvas.draw()
        ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
    ff.stdin.close()
    ff.wait()
    for lb, (o, H) in zip(LB, R):
        print(lb, {k: o[k] for k in ('ok', 'clean', 'T', 'clr_dyn', 'near', 'hit_dyn', 'hit_sta')})
    print('完成', a.out, len(T), '影格')


if __name__ == '__main__':
    main()
