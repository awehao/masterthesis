from PIL import Image, ImageDraw, ImageFont
import numpy as np, unicodedata
CJK_PATH="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
CJK_BOLD="/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
LAT="/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
LATB="/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
LAT_SCALE=0.985  # 12/17 講稿英數字比同 px 的 DejaVu 略窄
def fonts(px, bold=False):
    # TC index in ttc
    import PIL
    for idx in range(12):
        f=ImageFont.truetype(CJK_BOLD if bold else CJK_PATH, px, index=idx)
        if 'TC' in f.getname()[0]: cj=f;break
    return cj, ImageFont.truetype(LATB if bold else LAT, px * LAT_SCALE)
def is_cjk(ch):
    o=ord(ch)
    return (0x2E80<=o<=0x9FFF) or (0x3000<=o<=0x303F) or (0xFF00<=o<=0xFFEF) or (0xF900<=o<=0xFAFF) or ch in '、。；：「」（）｜，—…'
def runs(text):
    out=[]
    for ch in text:
        k=is_cjk(ch)
        if out and out[-1][0]==k: out[-1][1]+=ch
        else: out.append([k,ch])
    return out
def width(text, cj, la):
    return sum((cj if k else la).getlength(s) for k,s in runs(text))
def wrap(text, W, cj, la):
    lines=[];cur=''
    for ch in text:
        if width(cur+ch,cj,la)>W and cur:
            # avoid line-start punctuation
            if ch in '，。、；：）」,.;:)':
                cur+=ch; lines.append(cur); cur=''; continue
            lines.append(cur); cur=ch
        else: cur+=ch
    if cur: lines.append(cur)
    return lines
def draw_line(d, x, ytop, text, cj, la, fill=(34,34,34), cjk_top_off=None):
    # align by CJK ascent: place text so that baseline = ytop + asc
    asc=cj.getmetrics()[0]
    for k,s in runs(text):
        f=cj if k else la
        fa=f.getmetrics()[0]
        d.text((x, ytop+asc-fa), s, font=f, fill=fill)
        x+=f.getlength(s)
    return x
