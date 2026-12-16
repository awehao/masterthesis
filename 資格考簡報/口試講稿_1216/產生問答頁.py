#!/usr/bin/env python3
"""口試問答.md → 與講稿同樣式的 A4 圖片頁（1500×2122 JPEG），頁首頁尾比照原講稿。

用法：python3 產生問答頁.py 口試問答.md 原講稿頁圖資料夾 輸出資料夾 起始頁碼
原講稿頁圖資料夾：pdfimages -j 抽出的 p-000.jpg…（用來複製頁首左側文字與頁尾左側姓名日期）。
"""
import html
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

md, tpl_dir, out_dir, start_no = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), int(sys.argv[4])
out_dir.mkdir(parents=True, exist_ok=True)

# ---------- 1. md → HTML ----------
text = md.read_text(encoding="utf-8")
body = []
cur = None


def inline(s):
    return html.escape(s)


for line in text.splitlines():
    line = line.rstrip()
    if line.startswith("# "):
        continue
    if line.startswith("## "):
        body.append(f'<h2>{inline(line[3:])}</h2>')
    elif line.startswith("### "):
        m = re.match(r"### (Q\d+)\s+(.*)", line)
        cur = {"no": m.group(1), "q": m.group(2), "a": "", "p": ""}
    elif line.startswith("答：") and cur:
        cur["a"] = line[2:]
    elif line.startswith("頁：") and cur:
        cur["p"] = line[2:]
        body.append(
            f'<div class="q"><div class="hd"><span class="no">{cur["no"]}</span>{inline(cur["q"])}</div>'
            f'<div class="bd"><b>答：</b>{inline(cur["a"])}<div class="pg">可翻：第 {inline(cur["p"])} 頁</div></div></div>')
        cur = None
    elif line.startswith("> "):
        body.append(f'<div class="tip">{inline(line[2:])}</div>')
    elif line.strip():
        body.append(f'<p class="intro">{inline(line)}</p>')

CSS = """
@page { size: A4; margin: 26mm 13.3mm 15mm 13.3mm; }
html, body { margin: 0; padding: 0; }
body { font-family: "DejaVu Sans", "Noto Sans CJK TC", sans-serif; color: #1d1d20; -webkit-print-color-adjust: exact; }
p.intro { font-size: 12pt; line-height: 1.47; margin: 0 0 2.2mm 0; }
.tip { background: #F5F0F7; border-radius: 2mm; padding: 1.8mm 3mm; font-size: 11pt; line-height: 1.5; color: #3a2e40; margin: 0 0 3mm 0; }
h2 { font-size: 13pt; font-weight: 700; color: #6B136D; border-left: 1.15mm solid #790C7F; padding-left: 2.2mm;
     margin: 4mm 0 2.4mm 0; line-height: 1.25; break-after: avoid; }
.q { border: .25mm solid #d3d3d5; border-radius: 2.2mm; margin: 0 0 2.6mm 0; break-inside: avoid; overflow: hidden; }
.q .hd { background: #F3ECF4; color: #6B136D; font-size: 12pt; font-weight: 700; padding: 1.3mm 3mm; line-height: 1.4; }
.q .hd .no { font-weight: 400; margin-right: .6em; }
.q .bd { font-size: 11.5pt; line-height: 1.47; padding: 1.6mm 3mm 1.8mm 3mm; text-align: justify; }
.q .bd b { color: #6B136D; }
.q .pg { color: #777; font-size: 9.5pt; margin-top: .6mm; }
"""
doc = ('<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>口試問答</title>'
       f'<style>{CSS}</style></head><body>' + "\n".join(body) + "</body></html>")

tmp = Path(tempfile.mkdtemp())
(tmp / "qa.html").write_text(doc, encoding="utf-8")
subprocess.run(["google-chrome", "--headless", "--disable-gpu", "--no-pdf-header-footer",
                f"--print-to-pdf={tmp / 'qa.pdf'}", (tmp / "qa.html").as_uri()],
               check=True, capture_output=True)
subprocess.run(["pdftoppm", "-png", "-scale-to-x", "1500", "-scale-to-y", "2122",
                str(tmp / "qa.pdf"), str(tmp / "pg")], check=True)
raw = sorted(tmp.glob("pg-*.png"))

# ---------- 2. 頁首頁尾 ----------
CJK = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
CJKB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
LAT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def tc(path, px):
    for i in range(12):
        f = ImageFont.truetype(path, px, index=i)
        if "TC" in f.getname()[0]:
            return f


def mixed(d, x, y_base, s, cj, la, fill):
    """以基線 y_base 畫中英混排；回傳結束 x。"""
    for ch in s:
        f = cj if ord(ch) > 0x2E80 else la
        d.text((x, y_base), ch, font=f, fill=fill, anchor="ls")
        x += f.getlength(ch)
    return x


def mixed_w(s, cj, la):
    return sum((cj if ord(c) > 0x2E80 else la).getlength(c) for c in s)


tpl = Image.open(tpl_dir / "p-002.jpg").convert("RGB")   # 第 3 頁（章節頁）當頁首頁尾樣板
PURPLE, TITLE, GRAY = (110, 22, 110), (28, 27, 32), (112, 112, 116)
f23, f23b, la23 = tc(CJK, 23), tc(CJKB, 23), ImageFont.truetype(LAT, 23)
f42, f42b, la42 = tc(CJK, 42), tc(CJKB, 42), ImageFont.truetype(LAT, 42)

N = len(raw)
for i, p in enumerate(raw):
    im = Image.open(p).convert("RGB")
    d = ImageDraw.Draw(im)
    # 頂條＋頁首左側文字＋標題底線：直接取樣板像素
    im.paste(tpl.crop((0, 0, 1500, 80)).copy(), (0, 0))
    d.rectangle([1100, 30, 1500, 80], fill="white")            # 清掉「正式投影片 03」
    im.paste(tpl.crop((0, 140, 1500, 152)), (0, 140))           # 標題底線
    # 頁首右側
    x = 1404 - mixed_w(f"口試問答 {i + 1}/{N}", f23b, la23)
    x = mixed(d, x, 64, "口試問答", f23b, la23, PURPLE)
    mixed(d, x, 64, f" {i + 1}/{N}", f23, la23, PURPLE)
    # 標題
    x = mixed(d, 93, 130, "Q&A", f42, la42, TITLE)
    mixed(d, x + 32, 129, "口試委員可能提問" + ("與回答要點" if i == 0 else "（續）"), f42b, la42, TITLE)
    # 頁尾：線＋左側「陳文顥 / 2026.12.21 •」取樣板像素，其後寫「口試問答」
    im.paste(tpl.crop((0, 2040, 1500, 2050)), (0, 2040))
    left = np.asarray(tpl.convert("L"))[2058:2092, 90:700] < 170
    cols = np.where(left.any(0))[0] + 90
    gaps = np.where(np.diff(cols) > 14)[0]
    cut, nxt = cols[gaps[-2]] + 1, cols[gaps[-2] + 1]               # 「•」之後、「投影片 03」之前
    d.rectangle([80, 2055, 700, 2095], fill="white")
    im.paste(tpl.crop((80, 2055, cut + 3, 2095)), (80, 2055))
    mixed(d, nxt, 2083, "口試問答", f23, la23, GRAY)
    s = f"講稿 PDF {start_no + i:02d}"
    mixed(d, 1404 - mixed_w(s, f23, la23), 2083, s, f23, la23, GRAY)
    im.save(out_dir / f"qa-{i + 1:02d}.jpg", quality=80, subsampling=2)
    print(out_dir / f"qa-{i + 1:02d}.jpg")
