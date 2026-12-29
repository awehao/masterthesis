#!/usr/bin/env python3
"""更難的家：俯視圖（家具、方盒、行人路線照場景檔畫；灰線＝新版 8 趟實際走過的路，格局 A）＋量新方盒離現在路線多近、縫口多寬。"""
import json, sys, numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from matplotlib import font_manager as fm
from matplotlib.transforms import Affine2D
M = '/home/howardchen/masterthesis'
for f in fm.findSystemFonts():
    if 'NotoSansCJK' in f and 'Regular' in f: fm.fontManager.addfont(f); plt.rcParams['font.family'] = fm.FontProperties(fname=f).get_name(); break
S = json.load(open(M + '/evaluation/experiments/20261121_m8_house_r2w3_scene.json'))
OB = json.load(open(M + '/evaluation/results/mission/mission_obstacles_m8_house_r2w3c.json'))
R = [json.loads(l) for l in open(M + '/後續研究/E_整機協調比較/新情況40種_1228/isaac.jsonl')]
runs = [r['run'] for r in R if r['group'] == 'NM' and (r.get('lay') or 'A') == 'A' and r['verdict'].startswith('OK')][:8]
P = [np.load('%s/evaluation/runs/m8house_d2_unified_%d/log.npz' % (M, n))['L'][::10, 1:3] for n in runs]
NEW_W = json.load(open(sys.argv[2]))['walkers'] if len(sys.argv) > 2 else []


def dist(p, c, s, yaw=0.0):
    a = np.radians(yaw); d = p - np.array(c[:2]); q = np.c_[np.cos(a) * d[:, 0] + np.sin(a) * d[:, 1], -np.sin(a) * d[:, 0] + np.cos(a) * d[:, 1]]
    e = np.maximum(np.abs(q) - np.array(s[:2]) / 2, 0); return np.hypot(e[:, 0], e[:, 1])


new = [o for o in OB['static_unknown'] if o['name'].startswith('unknown_c')]
A = np.vstack(P)
for o in new:
    d = dist(A, (o['x'], o['y']), o['size'], o['yaw_deg']); g = min((max(0, np.hypot(*np.maximum(np.abs(np.array([o['x'], o['y']]) - np.array(f['c'][:2])) - (np.array(o['size'][:2]) + np.array(f['s'][:2])) / 2, 0))), f.get('zh') or f['name']) for f in S['furniture'] + S['walls'])
    print('%-12s 離現在路線（車中心）最近 %.2f m；離最近的家具或牆 %.2f m（%s）' % (o['zone'], d.min(), g[0], g[1]))
fig, ax = plt.subplots(figsize=(11.5, 6.2))                    # 橫軸＝世界 y、縱軸＝世界 x（同論文俯視圖）
def box(c, s, col, yaw=0, **k):
    r = Rectangle((-s[1] / 2, -s[0] / 2), s[1], s[0], fc=col, **k); r.set_transform(Affine2D().rotate_deg(-yaw).translate(c[1], c[0]) + ax.transData); ax.add_patch(r)
for w in S['walls']: box(w['c'], w['s'], '#555')
for f in S['furniture']:
    box(f['c'], f['s'], '#d9c7a3', ec='#8a7750', lw=.8)
    if f['zh'] in ('茶几', '沙發', '床', '電視櫃', '層架', '雙人沙發', '書桌'): ax.text(f['c'][1], f['c'][0], f['zh'], ha='center', va='center', fontsize=8)
dr = S['drawer']['footprint']; box(((dr[0] + dr[1]) / 2, (dr[2] + dr[3]) / 2), (dr[1] - dr[0], dr[3] - dr[2]), '#9db7d5', ec='#456'); ax.text(10.3, -4.35, '抽屜', ha='center', fontsize=8)
for i, p in enumerate(P): ax.plot(p[:, 1], p[:, 0], color='#8a8a8a', lw=.8, alpha=.6, label='新版現在走的路（8 趟）' if i == 0 else None)
for o in OB['static_unknown']:
    n = o['name'].startswith('unknown_c'); box((o['x'], o['y']), o['size'], '#c0392b' if n else '#e8a79f', o['yaw_deg'], ec='#7b241c', lw=.8, label=None)
ax.plot([], [], 's', color='#c0392b', label='多放的 6 個方盒'); ax.plot([], [], 's', color='#e8a79f', label='原本就有的雜物')
for i, w in enumerate(OB['walkers']): ax.annotate('', (w['p1'][1], w['p1'][0]), (w['p0'][1], w['p0'][0]), arrowprops=dict(arrowstyle='<->', color='#1f6fb2', lw=1.6))
for i, w in enumerate(NEW_W): ax.annotate('', (w['p1'][1], w['p1'][0]), (w['p0'][1], w['p0'][0]), arrowprops=dict(arrowstyle='<->', color='#d17a00', lw=1.8, ls='--'))
ax.plot([], [], color='#1f6fb2', label='現在的行人（4 位）')
if NEW_W: ax.plot([], [], color='#d17a00', ls='--', label='新加的行人（%d 位）' % len(NEW_W))
ax.plot(-4.5, 1.5, '*', ms=13, color='#2e7d32', label='起點')
ax.set_xlim(-7.3, 12.8); ax.set_ylim(5.3, -5.3); ax.set_aspect('equal'); ax.set_xlabel('y (m)'); ax.set_ylabel('x (m)')
ax.legend(loc='upper center', bbox_to_anchor=(.5, -.1), ncol=4, fontsize=9, frameon=False); fig.tight_layout(); fig.savefig(sys.argv[1], dpi=130)
for w in NEW_W:                                                # 新行人路線離家具、方盒、門口多近（路線要走得通）
    q = np.linspace(w['p0'], w['p1'], 200); m = min([(dist(q, f['c'], f['s']).min(), f.get('zh') or f['name']) for f in S['furniture'] + S['walls']] + [(dist(q, (o['x'], o['y']), o['size'], o['yaw_deg']).min(), o['name']) for o in OB['static_unknown']])
    c = min(dist(A, w0, (0, 0)).min() for w0 in (w['p0'], w['p1'])); print('%s 路線離最近的東西 %.2f m（%s，行人半徑 0.25）；兩端離機器人路線 %.2f m' % (w['name'], m[0], m[1], c))
