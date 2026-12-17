#!/usr/bin/env python3
"""把整頁 JPEG 依序組成 A4 圖片 PDF（JPEG 原檔直接嵌入、不重新壓縮），保留標題／作者／主旨。

用法：python3 組合講稿PDF.py 輸出.pdf 標題 作者 主旨 頁1.jpg 頁2.jpg …
"""
import sys
from PIL import Image

out, title, author, subject, *pages = sys.argv[1:]
W, H = 595.276, 841.89


def pdfstr(s):
    return "<" + ("﻿" + s).encode("utf-16-be").hex().upper() + ">"


objs = []          # 物件內容（bytes），編號＝索引＋1


def add(b):
    objs.append(b if isinstance(b, bytes) else b.encode("latin-1"))
    return len(objs)


catalog = add("")                      # 先佔位
pages_id = add("")
info = add(f"<< /Title {pdfstr(title)} /Author {pdfstr(author)} /Subject {pdfstr(subject)} "
           f"/Producer (jpeg-pages) >>")
kids = []
for p in pages:
    data = open(p, "rb").read()
    with Image.open(p) as im:
        w, h = im.size
        cs = {"RGB": "/DeviceRGB", "L": "/DeviceGray", "CMYK": "/DeviceCMYK"}[im.mode]
    img = add(f"<< /Type /XObject /Subtype /Image /Width {w} /Height {h} /ColorSpace {cs} "
              f"/BitsPerComponent 8 /Filter /DCTDecode /Length {len(data)} >>\nstream\n".encode() + data + b"\nendstream")
    content = f"q {W} 0 0 {H} 0 0 cm /Im0 Do Q".encode()
    cont = add(f"<< /Length {len(content)} >>\nstream\n".encode() + content + b"\nendstream")
    kids.append(add(f"<< /Type /Page /Parent {pages_id} 0 R /MediaBox [0 0 {W} {H}] "
                    f"/Resources << /XObject << /Im0 {img} 0 R >> >> /Contents {cont} 0 R >>"))
objs[catalog - 1] = f"<< /Type /Catalog /Pages {pages_id} 0 R >>".encode()
objs[pages_id - 1] = (f"<< /Type /Pages /Kids [{' '.join(f'{k} 0 R' for k in kids)}] /Count {len(kids)} >>").encode()

with open(out, "wb") as f:
    f.write(b"%PDF-1.7\n%\xe2\xe3\xcf\xd3\n")
    offs = []
    for i, b in enumerate(objs, 1):
        offs.append(f.tell())
        f.write(f"{i} 0 obj\n".encode() + b + b"\nendobj\n")
    xref = f.tell()
    f.write(f"xref\n0 {len(objs) + 1}\n0000000000 65535 f \n".encode())
    for o in offs:
        f.write(f"{o:010d} 00000 n \n".encode())
    f.write(f"trailer\n<< /Size {len(objs) + 1} /Root {catalog} 0 R /Info {info} 0 R >>\nstartxref\n{xref}\n%%EOF\n".encode())
print(out, len(kids), "頁")
