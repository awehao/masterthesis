"""原位換字：在指定文字列內用字形比對找到舊字串的位置，只清掉那幾格再畫上新字（新舊字寬需相同或較短）。"""
import numpy as np
from PIL import Image, ImageDraw
from lay import fonts, runs
from patch import draw, width
from collections import Counter


def _render(text, px, bold, h):
    cj, la = fonts(px, bold)
    w = int(width(text, cj, la)) + 4
    im = Image.new('L', (w, h), 0)
    draw(ImageDraw.Draw(im), 0, 0, text, cj, la, 255)
    return np.asarray(im).astype(float) / 255, cj, la


def swap(im, y0, y1, old, new, px, bold=False, x_lo=60, x_hi=1440, nth=0, ctx=None):
    """y0,y1：該行墨跡上下緣；ctx：比對用的前後文（含 old），提高定位準確度。"""
    a = np.asarray(im.convert('L')).astype(float)
    rgb = np.asarray(im.convert('RGB')).astype(int)
    key = ctx or old
    H = int(px * 1.6)
    t, cj, la = _render(key, px, bold, H)
    rows = np.where(t.any(1))[0]
    t = t[rows.min():rows.max() + 1]
    oy = rows.min()                          # 畫字原點到墨跡頂的距離
    th, tw = t.shape
    reg = (255 - a[y0 - 8:y1 + 8, x_lo:x_hi]) / 255
    best = (-1, 0, 0)
    tn = np.sqrt((t * t).sum())
    from numpy.lib.stride_tricks import sliding_window_view as sw
    win = sw(reg, (th, tw))                  # (ny, nx, th, tw)
    num = np.einsum('ijkl,kl->ij', win, t)
    den = np.sqrt(np.einsum('ijkl,ijkl->ij', win, win)) * tn + 1e-9
    sc = num / den
    order = np.argsort(sc, axis=None)[::-1]
    iy, ix = np.unravel_index(order[0], sc.shape)
    score = sc[iy, ix]
    ox = x_lo + ix                            # key 的畫字原點 x
    top = y0 - 8 + iy - oy                    # key 的畫字原點 y
    pre = key[:key.index(old)] if ctx else ''
    x_old = ox + width(pre, cj, la)
    w_old = width(old, cj, la)
    w_new = width(new, cj, la)
    assert w_new <= w_old + 0.5, (old, new, w_old, w_new)
    band = rgb[y0 - 4:y1 + 4, int(x_old):int(x_old + w_old)].reshape(-1, 3)
    lum = band.sum(1)
    bg = Counter(map(tuple, band)).most_common(1)[0][0]
    dark = band[lum < np.percentile(lum, 15)]
    ink = tuple(int(v) for v in np.median(dark, 0))
    d = ImageDraw.Draw(im)
    d.rectangle([round(x_old), y0 - 5, round(x_old + w_old) - 1, y1 + 5], fill=bg)
    draw(d, x_old + (w_old - w_new) / 2 if len(new) != len(old) else x_old, top, new, cj, la, ink)
    return dict(score=round(float(score), 3), x=round(x_old), top=top, ink=ink, bg=bg)


def retail(im, y0, y1, anchor, tail, px, x_end=1412, bold=False):
    """以 anchor（行內乾淨的前文）定位，清掉 anchor 之後到行尾，再接著畫 tail。tail 為空字串＝只截斷。"""
    a = np.asarray(im.convert('L')).astype(float)
    rgb = np.asarray(im.convert('RGB')).astype(int)
    H = int(px * 1.6)
    t, cj, la = _render(anchor, px, bold, H)
    rows = np.where(t.any(1))[0]
    t = t[rows.min():rows.max() + 1]
    oy = rows.min()
    th, tw = t.shape
    x_lo = 60
    reg = (255 - a[y0 - 8:y1 + 8, x_lo:1440]) / 255
    from numpy.lib.stride_tricks import sliding_window_view as sw
    win = sw(reg, (th, tw))
    tn = np.sqrt((t * t).sum())
    sc = np.einsum('ijkl,kl->ij', win, t) / (np.sqrt(np.einsum('ijkl,ijkl->ij', win, win)) * tn + 1e-9)
    iy, ix = np.unravel_index(np.argmax(sc), sc.shape)
    ox, top = x_lo + ix, y0 - 8 + iy - oy
    xs = ox + width(anchor, cj, la)
    band = rgb[y0 - 4:y1 + 4, x_lo:1440].reshape(-1, 3)
    lum = band.sum(1)
    bg = Counter(map(tuple, band)).most_common(1)[0][0]
    ink = tuple(int(v) for v in np.median(band[lum < np.percentile(lum, 3)], 0))
    d = ImageDraw.Draw(im)
    d.rectangle([round(xs), y0 - 5, x_end, y1 + 5], fill=bg)
    if tail:
        draw(d, xs, top, tail, cj, la, ink)
    return dict(score=round(float(sc[iy, ix]), 3), x=round(xs), end=round(xs + width(tail, cj, la)), ink=ink)


def blank(im, y0, y1, x0=70, x1=1412):
    """整行清空（用背景色）。"""
    rgb = np.asarray(im.convert('RGB')).astype(int)
    band = rgb[y0 - 4:y1 + 4, x0:x1].reshape(-1, 3)
    bg = Counter(map(tuple, band)).most_common(1)[0][0]
    ImageDraw.Draw(im).rectangle([x0, y0 - 5, x1, y1 + 5], fill=bg)
