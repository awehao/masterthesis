import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from PIL import Image
import numpy as np

SRC = "/home/howardchen/masterthesis/資格考簡報/逐頁內容/第11頁/右_實驗機器人示意.png"
FONT = FontProperties(fname="/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf")
color = sys.argv[1] if len(sys.argv) > 1 else "black"
out = sys.argv[2] if len(sys.argv) > 2 else "out.png"
grid = len(sys.argv) > 3

im = np.asarray(Image.open(SRC).convert("RGBA"))
H, W = im.shape[:2]
L, R = 520, 640
fig_w = (W + L + R) / 200
fig_h = (H + 40) / 200
fig = plt.figure(figsize=(fig_w, fig_h), dpi=200)
ax = fig.add_axes([0, 0, 1, 1])
ax.imshow(im, extent=(0, W, H, 0), zorder=1)
ax.set_xlim(-L, W + R); ax.set_ylim(H + 20, -20)
ax.axis("off")

# (label, target point on robot, label anchor)
left = [
    ("車尾收納盒",   (420, 520),  (-60, 420)),
    ("2D LiDAR",     (500, 880),  (-60, 800)),
    ("四輪全向底盤", (330, 1120), (-60, 1110)),
]
right = [
    ("UFACTORY Lite 6\n六軸手臂", (830, 160), (1320, 140)),
    ("手腕 RGB-D 相機", (1035, 392), (1320, 380)),
    ("夾爪",   (1115, 515), (1320, 560)),
]
fs = 24
for lab, (px, py), (tx, ty) in left:
    ax.plot([px, tx + 15], [py, ty], color=color, lw=1.6, zorder=5, solid_capstyle="round")
    ax.plot(px, py, "o", ms=7, color=color, zorder=6, markeredgecolor="white" if color == "black" else "black", markeredgewidth=1.2)
    ax.text(tx, ty, lab, ha="right", va="center", fontproperties=FONT, fontsize=fs, color=color, zorder=7)
for lab, (px, py), (tx, ty) in right:
    ax.plot([px, tx - 15], [py, ty], color=color, lw=1.6, zorder=5, solid_capstyle="round")
    ax.plot(px, py, "o", ms=7, color=color, zorder=6, markeredgecolor="white" if color == "black" else "black", markeredgewidth=1.2)
    ax.text(tx, ty, lab, ha="left", va="center", fontproperties=FONT, fontsize=fs, color=color, zorder=7, linespacing=1.3)
if grid:
    for g in range(0, max(W, H), 100):
        ax.axvline(g, color="red", lw=0.3); ax.axhline(g, color="red", lw=0.3)
        ax.text(g, -5, str(g), color="red", fontsize=6); ax.text(-30, g, str(g), color="red", fontsize=6)
fig.savefig(out, dpi=200, transparent=True, bbox_inches="tight", pad_inches=0.08)
