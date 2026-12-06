#!/usr/bin/env python3
"""第 21 頁右下：每個控制週期的滾動時域流程（紫／淺紫，與第 14 頁流程圖同色）。"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"          # 英數字用 STIX，避免標楷體的英數字間距過寬
PURPLE, LAV, INK = "#5b3a9b", "#ede7f6", "#1f1530"

steps = ["更新狀態\n與障礙", "線性化\n建立 $\\mathrm{QP}$", "求解最佳\n命令序列", "只執行\n首步命令"]
W, H = 4.9, 1.95
fig = plt.figure(figsize=(W, H), dpi=300)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")
bw, bh, gap, y0 = 0.98, 0.84, 0.30, 0.92
x0 = (W - (4 * bw + 3 * gap)) / 2
for i, t in enumerate(steps):
    x = x0 + i * (bw + gap)
    ax.add_patch(FancyBboxPatch((x, y0), bw, bh, boxstyle="round,pad=0,rounding_size=0.08",
                                fc=LAV, ec=PURPLE, lw=1.6))
    ax.text(x + bw / 2, y0 + bh / 2, t, ha="center", va="center", fontsize=14, color=INK, linespacing=1.35)
    if i < 3:
        ax.add_patch(FancyArrowPatch((x + bw + .03, y0 + bh / 2), (x + bw + gap - .03, y0 + bh / 2),
                                     arrowstyle="-|>", mutation_scale=15, lw=1.8, color=PURPLE))
# 回到下一個控制週期
xl, xr, yb = x0 + bw / 2, x0 + 3 * (bw + gap) + bw / 2, 0.42
ax.plot([xr, xr, xl], [y0, yb, yb], color=PURPLE, lw=1.6)
ax.add_patch(FancyArrowPatch((xl, yb), (xl, y0 - .02), arrowstyle="-|>", mutation_scale=12, lw=1.6, color=PURPLE))
ax.text((xl + xr) / 2, yb - 0.17, "每 $0.05\\,\\mathrm{s}$ 以新狀態重建", ha="center", va="center", fontsize=13.5, color=INK)
out = Path(__file__).resolve().parent / "右_滾動時域流程.png"
fig.savefig(out, dpi=300, transparent=True)
print(out)
