#!/usr/bin/env python3
"""式2：四輪十字配置的輪速映射（含 4×3 矩陣 W）。matplotlib mathtext 不支援矩陣，矩陣元素逐格排、方括號用線段畫。
字級 34、300 dpi，與 產生公式圖.py 同尺度（投影片依 22/34 縮放）。"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["mathtext.fontset"] = "stix"
plt.rcParams["font.family"] = "STIXGeneral"

FS = 34
W = [["0", "1", "L"], ["-1", "0", "L"], ["0", "-1", "L"], ["1", "0", "L"]]
fig = plt.figure(figsize=(9, 3), dpi=300)
tr = fig.dpi_scale_trans
mid = 1.5
lhs = fig.text(0.1, mid, r"$\dot{q}_w=\frac{1}{r_w}\,W\xi_B,\qquad W=$", fontsize=FS, va="center", transform=tr)
fig.canvas.draw()
bb = lhs.get_window_extent().transformed(tr.inverted())
x0 = bb.x1 + 0.10                      # 左方括號位置（吋）
row_h, col_w = 0.50, 0.78
top = mid + 1.5 * row_h
for r, row in enumerate(W):
    for c, v in enumerate(row):
        fig.text(x0 - 0.10 + (c + 1) * col_w - 0.08, top - r * row_h, f"${v}$", fontsize=FS, ha="right", va="center", transform=tr)
x1 = x0 - 0.10 + 3 * col_w + 0.06      # 右方括號位置
yt, yb = top + 0.30, top - 3 * row_h - 0.30
for x, s in ((x0, 1), (x1, -1)):
    fig.add_artist(plt.Line2D([x, x], [yb, yt], lw=2.2, color="black", transform=tr))
    for y in (yb, yt):
        fig.add_artist(plt.Line2D([x, x + s * 0.10], [y, y], lw=2.2, color="black", transform=tr))
out = Path(__file__).resolve().parent / "式2_輪速映射.png"
fig.savefig(out, dpi=300, transparent=True)          # 不用 bbox_inches="tight"（會把以吋座標定位的線段與文字裁掉），改依透明邊界裁切
from PIL import Image
im = Image.open(out); x0_, y0_, x1_, y1_ = im.getbbox(); pad = 12
im.crop((max(x0_ - pad, 0), max(y0_ - pad, 0), x1_ + pad, y1_ + pad)).save(out)
print(out)
