#!/usr/bin/env python3
"""論文 3.4 節示意圖（精簡版，示意、非量測資料）。

(a) 時間窗內各次觀測（由淺至深）：動態障礙物位置持續移動、淨位移大；未知靜物各次位置幾乎重疊、淨位移接近零。
(b) 地圖牆面點以零速度併入 CBF，虛線為安全距離；底盤閃避動態障礙物時不被推向牆面。
(c) 底盤追蹤權重倍數 1 − (1 − c_Q) s_h 隨最小屏障值 h_min 變化（c_Q 取 0.2 作圖，軸只標符號）。
12/06 Howard：前版太雜亂 ⇒ 每格只留一個概念；圖中不用「行人」，一律寫動態障礙物。
字級依 figure_style：印刷寬 5.8 in、最小 11 pt；分圖只標 (a)(b)(c)，說明寫在圖說。
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, fontManager
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

OUT = Path(__file__).resolve().parent
FONT_PATH = OUT.parents[1] / "fonts/kaiu.ttf"
fontManager.addfont(str(FONT_PATH))
FONT = FontProperties(fname=str(FONT_PATH)); FONT.set_math_fontfamily("stix")
plt.rcParams.update({"pdf.fonttype": 42, "ps.fonttype": 42, "mathtext.fontset": "stix",
                     "savefig.facecolor": "white", "font.family": FONT.get_name()})
INK, GRAY, LIGHT, NAVY, PALE = "#151515", "#777777", "#eeeeee", "#2b4c6f", "#e9eef4"
FS = 11


def label(ax, x, y, s, color=INK, ha="center", va="center"):
    ax.text(x, y, s, fontproperties=FONT, fontsize=FS, color=color, ha=ha, va=va, zorder=20)


def arrow(ax, p, q, color=INK, lw=1.4, ms=9):
    ax.add_patch(FancyArrowPatch(tuple(p), tuple(q), arrowstyle="-|>", mutation_scale=ms, lw=lw,
                                 color=color, shrinkA=0, shrinkB=0, zorder=8))


def obs(ax, xy, k, n=4, r=0.13):
    """第 k 次觀測（0 最舊），越新越深。"""
    a_ = 0.25 + 0.75 * k / (n - 1)
    ax.add_patch(Circle(xy, r, fc=LIGHT, ec=INK, lw=1.0, alpha=a_, zorder=4 + k))


W, H = 5.8, 1.85
fig = plt.figure(figsize=(W, H), dpi=300)
a = fig.add_axes([0.010, 0.14, 0.300, 0.85])
b = fig.add_axes([0.345, 0.14, 0.330, 0.85])
c = fig.add_axes([0.770, 0.37, 0.215, 0.46])
for ax in (a, b):
    ax.set_aspect("equal"); ax.axis("off")

# ---------------- (a) 依淨位移區分動態與靜態
a.set_xlim(0, 2.0); a.set_ylim(0, 1.75)
label(a, 0.18, 1.33, "動態", NAVY)
for k, x in enumerate(np.linspace(0.62, 1.78, 4)):
    obs(a, (x, 1.33), k)
arrow(a, (0.62, 1.08), (1.78, 1.08), NAVY)
label(a, 1.20, 0.90, "淨位移大", NAVY)
label(a, 0.18, 0.45, "靜態", INK)
for k, (dx, dy) in enumerate([(-0.04, 0.02), (0.03, -0.02), (-0.01, -0.03), (0.02, 0.02)]):
    obs(a, (1.20 + dx, 0.45 + dy), k)
label(a, 1.20, 0.13, r"淨位移$\approx 0$", INK)

# ---------------- (b) 牆面點以零速度併入 CBF
b.set_xlim(0, 2.2); b.set_ylim(0, 1.75)
b.add_patch(Rectangle((0.0, 1.50), 2.2, 0.25, fc="#d9d9d9", ec=GRAY, lw=0.8, hatch="////", zorder=6))
for x in (0.55, 0.85, 1.15):
    b.add_patch(Circle((x, 1.50), 0.24, fc="none", ec=GRAY, lw=0.9, ls=(0, (3, 2)), zorder=2))
    b.add_patch(Rectangle((x - 0.035, 1.465), 0.07, 0.07, fc=INK, ec=INK, zorder=7))
label(b, 1.46, 1.30, "牆面點", INK, ha="left")
label(b, 1.46, 1.10, r"$v=0$", INK, ha="left")
pB = np.array([0.85, 0.72])
b.add_patch(Circle(pB, 0.22, fc=PALE, ec=NAVY, lw=1.2, zorder=4))
label(b, pB[0], pB[1], "底盤", NAVY)
arrow(b, (0.85, 0.96), (0.85, 1.20), NAVY)
label(b, 0.76, 1.08, "閃避", NAVY, ha="right")
q = np.array([1.62, 0.30])
b.add_patch(Circle(q, 0.13, fc=LIGHT, ec=INK, lw=1.0, zorder=4))
arrow(b, (1.47, 0.35), (1.20, 0.47), INK, 1.2, 8)
label(b, 1.62, 0.07, "動態障礙物", INK)

# ---------------- (c) 追蹤權重倍數
hth, cQ = 1.0, 0.2
x0, x1 = -0.30, 1.60
h = np.linspace(x0, x1, 400)
qf = 1.0 - (1.0 - cQ) * np.clip(1.0 - h / hth, 0.0, 1.0)
c.plot(h, qf, color=NAVY, lw=1.8)
c.set_xlim(x0, x1); c.set_ylim(0.0, 1.12)
c.set_xticks([0, hth]); c.set_xticklabels([r"$0$", r"$h_{\mathrm{th}}$"])
c.set_yticks([cQ, 1]); c.set_yticklabels([r"$c_Q$", r"$1$"])
c.tick_params(labelsize=FS, length=2.5, colors=INK)
for sp in ("top", "right"):
    c.spines[sp].set_visible(False)
c.spines["left"].set_color(GRAY); c.spines["bottom"].set_color(GRAY)
c.text(-0.02, 1.06, "追蹤權重倍數", fontproperties=FONT, fontsize=FS, color=INK,
       ha="left", va="bottom", transform=c.transAxes)
c.text(0.5, -0.36, r"最小屏障值 $h_{\min}$", fontproperties=FONT, fontsize=FS, color=INK,
       ha="center", va="top", transform=c.transAxes)

for x, t in ((0.160, "(a)"), (0.510, "(b)"), (0.865, "(c)")):
    fig.text(x, 0.012, t, fontproperties=FONT, fontsize=FS, color=INK, ha="center", va="bottom")

png = OUT / "obstacle_classification_weighting.png"
fig.savefig(png, dpi=300)
fig.savefig(OUT / "obstacle_classification_weighting.pdf")
print(png)
