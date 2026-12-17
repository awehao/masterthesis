#!/usr/bin/env python3
"""把原講稿 PDF 指定頁的整頁 JPEG 換掉，其餘物件（書籤、ICC 色彩、Info）照抄，重建 xref。

用法：python3 替換頁圖.py 原稿.pdf 輸出.pdf 新標題 頁圖資料夾
頁圖資料夾內 p-NNN.jpg（NNN＝頁索引，0 起算）即替換對應頁。原稿須為單一傳統 xref、每頁一張圖。
"""
import os, re, subprocess, sys

src, out, new_title, folder = sys.argv[1:5]
b = open(src, 'rb').read()
assert b.count(b'startxref') == 1, '原稿有增量更新，不適用'
lst = subprocess.run(['pdfimages', '-list', src], capture_output=True, text=True, check=True).stdout.splitlines()[2:]
page_obj = {int(f[0]) - 1: int(f[10]) for f in (ln.split() for ln in lst)}

xref_at = int(re.search(rb'startxref\s+(\d+)', b).group(1))
tail = b[xref_at:]
m = re.match(rb'xref\s+(\d+)\s+(\d+)\s*\n', tail)
first, n = int(m.group(1)), int(m.group(2))
ents = re.findall(rb'(\d{10}) (\d{5}) ([nf])', tail[m.end():m.end() + 20 * n + 40])[:n]
offset = {first + i: int(o) for i, (o, g, t) in enumerate(ents) if t == b'n' and int(o) > 0}
trailer = re.search(rb'trailer\s*(<<.*?>>)\s*startxref', tail, re.S).group(1)

new = {}
for name in os.listdir(folder):
    mm = re.fullmatch(r'p-(\d{3})\.jpg', name)
    if mm:
        new[page_obj[int(mm.group(1))]] = (int(mm.group(1)) + 1, open(os.path.join(folder, name), 'rb').read())

order = sorted(offset, key=offset.get)
bounds = {oid: (offset[oid], offset[order[i + 1]] if i + 1 < len(order) else xref_at) for i, oid in enumerate(order)}
info_oid = int(re.search(rb'/Info\s+(\d+)', trailer).group(1))

outb = bytearray(b[:offset[order[0]]])
newoff, replaced = {}, []
for oid in order:
    s, e = bounds[oid]
    chunk = b[s:e]
    if oid in new:
        pg, data = new[oid]
        hdr = re.match(rb'\d+ 0 obj\s*(<<.*?>>)\s*stream', chunk, re.S).group(1)
        hdr = re.sub(rb'/Length\s+\d+', b'/Length %d' % len(data), hdr)
        chunk = b'%d 0 obj\n' % oid + hdr + b'\nstream\n' + data + b'\nendstream\nendobj\n\n'
        replaced.append(pg)
    elif oid == info_oid:
        t = b'<FEFF' + new_title.encode('utf-16-be').hex().upper().encode() + b'>'
        chunk = re.sub(rb'/Title\s*(\((?:\\.|[^\\)])*\)|<[0-9A-Fa-f\s]*>)', lambda _: b'/Title ' + t, chunk, count=1)
    newoff[oid] = len(outb)
    outb += chunk
xref_new = len(outb)
outb += b'xref\n0 %d\n0000000000 65535 f \n' % (max(offset) + 1)
for oid in range(1, max(offset) + 1):
    outb += (b'%010d 00000 n \n' % newoff[oid]) if oid in newoff else b'0000000000 65535 f \n'
outb += b'trailer\n' + trailer + b'\nstartxref\n%d\n%%%%EOF\n' % xref_new
open(out, 'wb').write(outb)
print(out, '替換頁：', sorted(replaced))
