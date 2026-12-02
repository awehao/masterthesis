#!/usr/bin/env python3
"""住宅代表案例之移動中操作疊影圖：讀 composite 輸出與 ghost_meta.json，裁切、排版並以相機投影標註各時刻編號。
    python3 -I build_figure.py <out_prefix> door=<render_dir>:<comp_dir> table=... drawer=...
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from PIL import Image

FONT = FontProperties(fname='/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf')
plt.rcParams.update({'pdf.fonttype': 42, 'savefig.facecolor': 'white'})
OUT = sys.argv[1]
SRC = dict(kv.split('=') for kv in sys.argv[2:])
CROP = dict(door=(520, 0, 1480, 1000), table=(370, 195, 1710, 1025), drawer=(0, 140, 1640, 1080))
TITLE = dict(door='(a) 開門', table='(b) 茶几圓柱之移動中夾取', drawer='(c) 開抽屜')
LBL_OFF = dict(door={2: (0, 30), 3: (0, -95)}, table={}, drawer={3: (-48, 0), 4: (48, 0)})                          # 個別標籤位移（像素，裁切後座標）


def look_R(eye, tgt):
    z = np.asarray(tgt, float) - np.asarray(eye, float); z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def project(spec, p, W=1920, H=1080):
    Rm = look_R(spec['eye'], spec['tgt'])
    pc = Rm.T @ (np.asarray(p, float) - np.asarray(spec['eye'], float))
    f = (W / 2) / math.tan(math.radians(spec['hfov_deg']) / 2)
    return W / 2 + f * pc[0] / pc[2], H / 2 + f * pc[1] / pc[2]


def panel(ax, nm):
    rdir, cdir = SRC[nm].split(':')
    meta = json.load(open(Path(rdir) / 'ghost_meta.json'))['seqs'][nm]
    im = Image.open(Path(cdir) / f'{nm}_ghost.png')
    x0, y0, x1, y1 = CROP[nm]
    ax.imshow(np.asarray(im.crop((x0, y0, x1, y1))))
    fr = sorted(meta['frames'], key=lambda f: f['t'])
    rows = []
    for n, f in enumerate(fr, 1):
        u, v = project(meta['spec'], [f['base'][0], f['base'][1], 0.0])
        du, dv = LBL_OFF[nm].get(n, (0, 0))
        ax.annotate(str(n), (u - x0 + du, v - y0 + 26 + dv), ha='center', va='center', fontsize=7.5, color='white', fontweight='bold',
                    bbox=dict(boxstyle='circle,pad=0.25', fc='#c0392b' if f['key'] else '#34495e', ec='white', lw=0.8))
        rows.append((n, f['t'], f['key'], f['door_deg']))
    ax.set_xlim(0, x1 - x0); ax.set_ylim(y1 - y0, 0); ax.axis('off')
    ax.set_title(TITLE[nm], fontproperties=FONT, fontsize=10, y=-0.11)
    return rows


FW = 4.8                                                                                                          # 圖寬（英吋）＝論文中 0.8 倍文字寬，字級即實際大小
fig = plt.figure(figsize=(FW, FW * 5.9 / 6.2))
wd, wt = 960 / 1000, 1340 / 830
h1 = 0.40
axd = fig.add_axes([0.0, 0.56, 0.98 * wd / (wd + wt), h1])
axt = fig.add_axes([0.02 + 0.98 * wd / (wd + wt), 0.56, 0.98 * wt / (wd + wt), h1])
axr = fig.add_axes([0.12, 0.04, 0.76, 0.46])
info = {nm: panel(ax, nm) for nm, ax in (('door', axd), ('table', axt), ('drawer', axr))}
for ext in ('png', 'pdf'):
    fig.savefig(f'{OUT}.{ext}', dpi=300, bbox_inches='tight', pad_inches=0.02)
json.dump(info, open(f'{OUT}_labels.json', 'w'), ensure_ascii=False, indent=1)
for nm, rr in info.items():
    print(nm, [(n, round(t, 2), 'key' if k else '') for n, t, k, _ in rr])
