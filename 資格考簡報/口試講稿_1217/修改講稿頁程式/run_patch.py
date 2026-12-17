"""12/17 講稿（88 頁、1488×2105）核對修正：逐段替換頁圖文字。原頁圖用 pdfimages -j 抽出放 img/。"""
import os, shutil, sys
import numpy as np
from PIL import Image
from patch import patch
from bands import bands

OUT = 'img2'
os.makedirs(OUT, exist_ok=True)


def para(pg, y_lo, y_hi, first, new, x0=None, xr=1400, W=None, pitch=None, extra=(), xmin=60, px=30, cal=0, bold=False, thr=140, fix=None):
    """在 [y_lo, y_hi] 內自動找各行上緣；first＝原段第一行文字（用來對字級與位置）。"""
    bs = [b for b in bands(pg, y_lo, y_hi, xmin, 1440, thr) if b[2] >= 14]
    tops = [b[0] for b in bs]
    bottom = bs[-1][1]
    if x0 is None:
        x0 = min(b[3] for b in bs)
    if W is None:
        W = 1378 - x0
    if pitch is None:   # 三行以上取中位行距；否則用版面預設（公式頁 44、口頭講稿 46、公式速查 42）
        pitch = float(np.median(np.diff(tops))) if len(tops) >= 3 else 44.0
    return (pg, first, tops, bottom, x0, xr, new, pitch, W, extra, dict(px=px, cal=cal, bold=bold, thr=thr, fix=fix))


P = []
R = []   # 行尾改寫：(頁索引, 行上緣, 行下緣, 定位前文, 新行尾, px, [整行清空的 (y0,y1)…])
S = []   # 原位換字：(頁索引, 行上緣, 行下緣, 舊字, 新字, px, 前後文)
exec(open('patches.py', encoding='utf-8').read())

only = set(int(a) for a in sys.argv[1:])
pages = {}
for pg, first, tops, bottom, x0, xr, new, pitch, W, extra, kw in P:
    if only and pg + 1 not in only:
        continue
    im = pages.setdefault(pg, Image.open(f'img/p-{pg:03d}.jpg').convert('RGB'))
    info = patch(im, first, tops, bottom, x0, xr, new, pitch, W, extra_clear=extra, **kw)
    flag = '' if info['n_new'] <= info['n_orig'] else '  <<< 行數超過原段'
    print(pg + 1, {k: info[k] for k in ('px', 'score', 'dx', 'dy', 'ink', 'bg', 'n_orig', 'n_new')},
          f'x0={x0} pitch={pitch:.1f}', flag)
    for ln in info['lines']:
        print('    |', ln)
from swap import swap, retail, blank
for pg, y0, y1, anchor, tail, px, more in R:
    if only and pg + 1 not in only:
        continue
    im = pages.setdefault(pg, Image.open(f'img/p-{pg:03d}.jpg').convert('RGB'))
    info = retail(im, y0, y1, anchor, tail, px)
    for b0, b1 in more:
        blank(im, b0, b1)
    print(pg + 1, 'retail', anchor[-8:], '→', tail, info, '  <<< 比對分數偏低' if info['score'] < 0.8 else '')
for pg, y0, y1, old, new, px, ctx, *bold in S:
    if only and pg + 1 not in only:
        continue
    im = pages.setdefault(pg, Image.open(f'img/p-{pg:03d}.jpg').convert('RGB'))
    info = swap(im, y0, y1, old, new, px, ctx=ctx, bold=bool(bold and bold[0]))
    print(pg + 1, 'swap', old, '→', new, info, '  <<< 比對分數偏低' if info['score'] < 0.8 else '')
for pg, im in pages.items():
    im.save(f'{OUT}/p-{pg:03d}.jpg', quality=90, subsampling=0)  # 與原稿相同（q90、4:4:4）
