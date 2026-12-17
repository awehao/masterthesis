"""在講稿圖片頁上替換段落文字：自動對齊原字級、位置、顏色，換行規則比照原稿（中文逐字、英數詞不拆）。"""
import re
from collections import Counter
import numpy as np
from PIL import Image, ImageDraw
from lay import fonts, is_cjk, runs

NOSTART = set('，。、；：）」,.;:)』')


def tokens(text):
    # 數字與單位之間改不斷行空白，避免「0.05」與「m」被拆到兩行
    text = re.sub(r'(?<=\d) (?=[A-Za-zμ°%])', '\u00a0', text)
    out = []
    for m in re.finditer(r'[^ \t⺀-鿿　-〿＀-￯、。；：「」（）｜，]+|[ \t]|.', text):
        out.append(m.group(0))
    return out


def width(s, cj, la):
    return sum((cj if k else la).getlength(t) for k, t in runs(s))


def wrap(text, W, cj, la):
    lines, cur = [], ''
    for tk in tokens(text):
        if tk == ' ' and not cur:
            continue
        if width(cur + tk, cj, la) <= W or not cur or tk in NOSTART:
            cur += tk
        else:
            lines.append(cur.rstrip())
            cur = '' if tk == ' ' else tk
    if cur:
        lines.append(cur.rstrip())
    return lines


def render(size, x, y, text, cj, la, fill):
    im = Image.new('L', size, 0)
    d = ImageDraw.Draw(im)
    asc = cj.getmetrics()[0]
    for k, s in runs(text):
        f = cj if k else la
        d.text((x, y + asc - f.getmetrics()[0]), s, font=f, fill=255)
        x += f.getlength(s)
    return np.asarray(im)


def draw(d, x, y, text, cj, la, fill):
    asc = cj.getmetrics()[0]
    for k, s in runs(text):
        f = cj if k else la
        d.text((x, y + asc - f.getmetrics()[0]), s, font=f, fill=fill)
        x += f.getlength(s)


def patch(im, first_line_orig, tops, bottom, x0, xr, new_text, pitch, W, extra_clear=(), px=None, cal=0, bold=False, thr=140, fix=None):
    """tops：原段各行墨跡上緣；bottom：原段最後一行下緣；x0：行首；xr：清除右界；W：換行寬。"""
    a = np.asarray(im.convert('L')).astype(int)
    rgb = np.asarray(im.convert('RGB')).astype(int)
    T = tops[cal]
    # 1) 字級：用原第一行寬度挑最接近的 px
    meas = a[T:T + 34, x0 - 6:xr]
    cols = np.where((meas < thr).any(0))[0]
    w_orig = cols.max() - cols.min()
    best = px or min(range(22, 44), key=lambda p: abs(width(first_line_orig, *fonts(p, bold)) - w_orig))
    cj, la = fonts(best, bold)
    # 2) 位置：拿原第一行文字試排，找重疊最大的 dx, dy
    reg = (a[T - 16:T + 40, x0 - 8:xr] < thr + 10)
    bestscore, bdx, bdy = -1, 0, 0
    for dy in (range(-16, 6) if fix is None else ()):
        for dx in range(-6, 7):
            r = render((xr - x0 + 8, 56), 8 + dx, 16 + dy, first_line_orig, cj, la, 255) > 110
            s = (r & reg).sum() / max(1, (r | reg).sum())
            if s > bestscore:
                bestscore, bdx, bdy = s, dx, dy
    if fix is not None:
        bdx, bdy = fix
    # 3) 顏色：原段深色像素；背景：區域最常見顏色
    box = rgb[tops[0] - 4:bottom + 4, x0:xr].reshape(-1, 3)
    lum = box.sum(1)
    dark = box[lum < np.percentile(lum[lum < 450], 30)] if (lum < 450).any() else box
    ink = tuple(int(v) for v in np.median(dark, 0))
    bg = Counter(map(tuple, box)).most_common(1)[0][0]
    # 4) 清掉原段、重排新段
    d = ImageDraw.Draw(im)
    d.rectangle([x0 - 6, tops[0] - 7, xr, bottom + 6], fill=bg)
    for r in extra_clear:
        d.rectangle(r, fill=bg)
    lines = wrap(new_text, W, cj, la)
    for i, ln in enumerate(lines):
        draw(d, x0 + bdx, round(T + bdy + (i - cal) * pitch), ln, cj, la, ink)
    return dict(px=best, score=round(bestscore, 3), dx=bdx, dy=bdy, ink=ink, bg=bg,
                n_orig=len(tops), n_new=len(lines), lines=lines)
