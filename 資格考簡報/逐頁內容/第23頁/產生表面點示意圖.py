#!/usr/bin/env python3
"""第 23 頁左側小圖：同一長形物體，(左) 群集中心＋外接圓 vs (右) 表面點＋小圓（示意，非量測資料）。
12/06 晚 Howard：表面點放第 23 頁、公式減少；圖依精簡原則，元素最少。配色同 產生避障幾何示意圖.py。"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
INK, ACC, PALE, OBJ, GRAY = "#1f1530", "#840684", "#f7ecf6", "#dcd9e0", "#8a8494"

fig, axs = plt.subplots(1, 2, figsize=(2.6, 1.25), dpi=300)
fig.subplots_adjust(left=0.01, right=0.99, top=0.99, bottom=0.01, wspace=0.08)
for ax, name in zip(axs, ("中心＋圓", "表面點")):
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_xlim(-0.72, 0.72); ax.set_ylim(-0.88, 0.60)
    ax.add_patch(Rectangle((-0.50, -0.14), 1.00, 0.28, fc=OBJ, ec=GRAY, lw=0.9, zorder=3))
    ax.text(0, -0.86, name, fontsize=13, color=INK, ha="center", va="bottom")
a, b = axs
a.add_patch(Circle((0, 0), 0.56, fc=PALE, ec=ACC, lw=1.0, ls=(0, (3, 2)), zorder=1))
a.plot(0, 0, "o", ms=3.5, color=ACC, zorder=5)
for x in (-0.40, -0.13, 0.13, 0.40):                  # 面向雷射一側（下緣）的回波點
    b.add_patch(Circle((x, -0.14), 0.13, fc=PALE, ec=ACC, lw=0.9, ls=(0, (3, 2)), zorder=1))
    b.plot(x, -0.14, "o", ms=3.5, color=ACC, zorder=5)
out = HERE / "左_表面點示意.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out)
