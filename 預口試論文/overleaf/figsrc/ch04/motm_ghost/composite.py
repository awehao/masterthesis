#!/usr/bin/env python3
"""疊影合成：full−bg 取遮罩；非關鍵時刻半透明疊上（抑制地面陰影），關鍵時刻不透明置頂。
    python3 -I composite.py <render_dir> <out_dir> [--alpha 0.45] [--crop seq:x0,y0,x1,y1 ...]"""
import argparse
import json
import os

import numpy as np
from PIL import Image
from scipy import ndimage as ndi

ap = argparse.ArgumentParser()
ap.add_argument('rdir')
ap.add_argument('odir')
ap.add_argument('--alpha', type=float, default=0.45)
ap.add_argument('--thr', type=float, default=14.0)
ap.add_argument('--crop', nargs='*', default=[])
ap.add_argument('--keep-shadow', action='store_true')
a = ap.parse_args()
os.makedirs(a.odir, exist_ok=True)
meta = json.load(open(os.path.join(a.rdir, 'ghost_meta.json')))
crops = {c.split(':')[0]: [int(v) for v in c.split(':')[1].split(',')] for c in a.crop}


def load(p):
    return np.asarray(Image.open(p).convert('RGB'), float)


def mask_of(full, bg, shadow_ok):
    d = np.abs(full - bg).max(axis=2)
    m = d > a.thr
    if not shadow_ok:                                                  # 陰影：三通道等比例變暗、色相不變
        r = (full + 1.0) / (bg + 1.0)
        rm = r.mean(axis=2)
        shadow = (rm < 0.97) & (rm > 0.15) & (r.std(axis=2) < 0.06)
        m &= ~shadow
    m = ndi.binary_opening(m, iterations=1)
    m = ndi.binary_closing(m, iterations=2)
    lab, n = ndi.label(m)
    if n:
        sz = ndi.sum(m, lab, range(1, n + 1))
        m = np.isin(lab, 1 + np.where(sz >= 150)[0])
    return ndi.gaussian_filter(m.astype(float), 0.8)


for nm, s in meta['seqs'].items():
    fr = s['frames']
    kj = next(f['j'] for f in fr if f['key'])
    bgN = load(os.path.join(a.rdir, f'{nm}_bg_normal.png'))
    bgD = load(os.path.join(a.rdir, f'{nm}_bg_dome.png'))
    comp = bgN.copy()
    ghosts = [f for f in fr if not f['key']]
    for i, f in enumerate(sorted(ghosts, key=lambda f: f['t'])):
        fN = load(os.path.join(a.rdir, f"{nm}_{f['j']:02d}_normal.png"))
        fD = load(os.path.join(a.rdir, f"{nm}_{f['j']:02d}_dome.png"))
        m = mask_of(fD, bgD, True)[:, :, None] * a.alpha
        comp = comp * (1 - m) + fN * m
    fN = load(os.path.join(a.rdir, f'{nm}_{kj:02d}_normal.png'))
    m = mask_of(fN, bgN, True)[:, :, None]
    comp = comp * (1 - m) + fN * m
    im = Image.fromarray(np.clip(comp, 0, 255).astype(np.uint8))
    if nm in crops:
        im = im.crop(tuple(crops[nm]))
    im.save(os.path.join(a.odir, f'{nm}_ghost.png'))
    print(nm, 'key t=%.2f' % fr[kj]['t'], 'ghost t=', [round(f['t'], 2) for f in ghosts])
