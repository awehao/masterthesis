"""12/17 講稿（88 頁、1488×2105）核對修正：逐段替換頁圖文字。原頁圖用 pdfimages -j 抽出放 img/。"""
import os, shutil, sys
import numpy as np
from PIL import Image
from patch import patch
from bands import bands

OUT = 'img2'
os.makedirs(OUT, exist_ok=True)


def para(pg, y_lo, y_hi, first, new, x0=None, xr=1400, W=None, pitch=None, extra=(), xmin=60, px=30, cal=0):
    """在 [y_lo, y_hi] 內自動找各行上緣；first＝原段第一行文字（用來對字級與位置）。"""
    bs = [b for b in bands(pg, y_lo, y_hi, xmin, 1440) if b[2] >= 14]
    tops = [b[0] for b in bs]
    bottom = bs[-1][1]
    if x0 is None:
        x0 = min(b[3] for b in bs)
    if W is None:
        W = 1378 - x0
    if pitch is None:
        pitch = float(np.mean(np.diff(tops))) if len(tops) > 1 else 44.0
    return (pg, first, tops, bottom, x0, xr, new, pitch, W, extra, px, cal)


P = []
exec(open('patches.py', encoding='utf-8').read())

only = set(int(a) for a in sys.argv[1:])
pages = {}
for pg, first, tops, bottom, x0, xr, new, pitch, W, extra, px, cal in P:
    if only and pg + 1 not in only:
        continue
    im = pages.setdefault(pg, Image.open(f'img/p-{pg:03d}.jpg').convert('RGB'))
    info = patch(im, first, tops, bottom, x0, xr, new, pitch, W, extra_clear=extra, px=px, cal=cal)
    flag = '' if info['n_new'] <= info['n_orig'] else '  <<< 行數超過原段'
    print(pg + 1, {k: info[k] for k in ('px', 'score', 'dx', 'dy', 'ink', 'bg', 'n_orig', 'n_new')},
          f'x0={x0} pitch={pitch:.1f}', flag)
    for ln in info['lines']:
        print('    |', ln)
for pg, im in pages.items():
    im.save(f'{OUT}/p-{pg:03d}.jpg', quality=80, subsampling=2)
