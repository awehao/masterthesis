#!/usr/bin/env python3
"""備用 6 左圖：三維光達與 2D 光達的側視示意（12/12）。
高度取自模擬模型 evaluation/models/omni_bot_manip.urdf：2D 光達離地約 0.265 m、手臂基座約 0.33 m（中心往前 0.11 m）、
底盤半徑約 0.30 m；手臂可達最高約 1.0 m。三維光達位置是建議（車尾立柱約 1.2 m），型號未定，所以不畫視角範圍。
重點只有一個：2D 掃描面看不到手臂高度的障礙，三維光達看得到。
"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()

INK, PURPLE, LAV, GRAY, ACC, PALE, OBJ = "#1f1530", "#5b3a9b", "#ede7f6", "#8a8494", "#840684", "#f7ecf6", "#dcd9e0"
ARM = "#6b6573"

fig, ax = plt.subplots(figsize=(5.8, 2.95), dpi=300)   # 投影片上以 5.8 in 寬放置，字級即實際字級
fig.subplots_adjust(left=0.01, right=0.99, top=0.99, bottom=0.01)
ax.set_aspect("equal")
ax.axis("off")
ax.set_xlim(-1.02, 2.93)
ax.set_ylim(-0.24, 1.76)
FS = 11.5

# 地面與高度尺
ax.plot([-0.74, 2.90], [0, 0], color=GRAY, lw=1.2)
sx = -0.92
ax.plot([sx, sx], [0, 1.5], color=GRAY, lw=0.9)
for z in (0, 0.5, 1.0, 1.5):
    ax.plot([sx - 0.03, sx + 0.03], [z, z], color=GRAY, lw=0.9)
    ax.text(sx + 0.06, z, f"{z:.1f} m" if z else "0", fontsize=9, color=GRAY, ha="left", va="center")

# 2D 光達掃描面（往前延伸）
Z2D = 0.265
ax.plot([0.04, 2.85], [Z2D, Z2D], color=PURPLE, lw=1.1, ls=(0, (5, 3)), zorder=2)
ax.plot([-0.80, -0.04], [Z2D, Z2D], color=PURPLE, lw=1.1, ls=(0, (5, 3)), zorder=2)
ax.text(0.36, Z2D - 0.035, "2D 光達掃描面（約 0.27 m）", fontsize=FS, color=PURPLE, ha="left", va="top")

# 底盤：下層、立柱、上板；中間留空給 2D 光達
ax.add_patch(Rectangle((-0.30, 0.05), 0.60, 0.15, fc=LAV, ec=PURPLE, lw=1.0, zorder=3))
for px in (-0.27, 0.24):
    ax.add_patch(Rectangle((px, 0.20), 0.03, 0.10, fc=LAV, ec=PURPLE, lw=0.8, zorder=3))
ax.add_patch(Rectangle((-0.30, 0.30), 0.60, 0.03, fc=LAV, ec=PURPLE, lw=1.0, zorder=3))
ax.add_patch(Rectangle((-0.035, 0.24), 0.07, 0.05, fc=PURPLE, ec=PURPLE, lw=0.8, zorder=4))
for wx in (-0.245, 0.245):
    ax.add_patch(Circle((wx, 0.05), 0.05, fc="white", ec=INK, lw=1.0, zorder=4))
ax.text(0.0, -0.06, "底盤", fontsize=FS, color=INK, ha="center", va="top")

# 手臂（伸向前方的示意姿態）
ax.add_patch(Rectangle((0.065, 0.33), 0.09, 0.07, fc=ARM, ec=ARM, zorder=4))
pts = [(0.11, 0.40), (0.11, 0.57), (0.32, 0.82), (0.58, 0.80)]
ax.plot(*zip(*pts), color=ARM, lw=4.2, solid_capstyle="round", zorder=5)
ax.plot([0.58, 0.67], [0.80, 0.80], color=ARM, lw=2.0, zorder=5)
ax.plot([0.66, 0.66], [0.77, 0.83], color=ARM, lw=2.0, zorder=5)
ax.text(0.47, 0.75, "手臂", fontsize=FS, color=INK, ha="center", va="top")

# 車尾立柱與三維光達
MX, MZ = -0.24, 1.22
ax.add_patch(Rectangle((MX - 0.02, 0.33), 0.04, MZ - 0.04 - 0.33, fc="#c9c4cf", ec=GRAY, lw=0.7, zorder=3))
ax.add_patch(FancyBboxPatch((MX - 0.06, MZ - 0.04), 0.12, 0.08, boxstyle="round,pad=0.005,rounding_size=0.02",
                            fc=ACC, ec=ACC, zorder=6))
ax.text(MX - 0.10, MZ + 0.08, "三維光達（車尾立柱，約 1.2 m）", fontsize=FS, color=ACC, ha="left", va="bottom")

# 桌子（桌緣懸在 2D 掃描面上方）
TX0, TX1 = 1.00, 2.00
ax.add_patch(Rectangle((TX0, 0.72), TX1 - TX0, 0.04, fc=OBJ, ec=GRAY, lw=1.0, zorder=3))
ax.add_patch(Rectangle((TX1 - 0.07, 0.0), 0.04, 0.72, fc=OBJ, ec=GRAY, lw=1.0, zorder=3))
ax.text(1.50, 0.78, "桌緣", fontsize=FS, color=INK, ha="center", va="bottom")

# 行人
PX = 2.58
for lx in (PX - 0.06, PX + 0.02):
    ax.add_patch(Rectangle((lx, 0.0), 0.05, 0.86, fc=OBJ, ec=GRAY, lw=0.8, zorder=3))
ax.add_patch(FancyBboxPatch((PX - 0.13, 0.86), 0.26, 0.56, boxstyle="round,pad=0.005,rounding_size=0.06",
                            fc=OBJ, ec=GRAY, lw=1.0, zorder=3))
ax.add_patch(Circle((PX, 1.53), 0.09, fc=OBJ, ec=GRAY, lw=1.0, zorder=3))
ax.text(PX, -0.06, "行人", fontsize=FS, color=INK, ha="center", va="top")

# 2D 回波：只打到桌腳與行人腿
for hx in (TX1 - 0.07, PX - 0.06):
    ax.plot(hx, Z2D, marker="x", ms=6.5, mew=1.6, color=PURPLE, zorder=7)

# 三維光達射線：打到桌緣與行人上半身
for tx, tz in ((TX0, 0.745), (PX - 0.13, 1.15)):
    ax.plot([MX, tx], [MZ, tz], color=ACC, lw=1.0, ls=(0, (1.5, 2)), zorder=2)
    ax.plot(tx, tz, marker="x", ms=6.5, mew=1.6, color=ACC, zorder=7)

# 圖例（上方一列）
LZ = 1.67
ax.plot([-0.40, -0.22], [LZ, LZ], color=ACC, lw=1.0, ls=(0, (1.5, 2)))
ax.plot(-0.31, LZ, marker="x", ms=5.5, mew=1.4, color=ACC)
ax.text(-0.16, LZ, "三維光達回波", fontsize=FS - 0.5, color=INK, va="center")
ax.plot(0.62, LZ, marker="x", ms=5.5, mew=1.4, color=PURPLE)
ax.text(0.71, LZ, "2D 光達回波", fontsize=FS - 0.5, color=INK, va="center")

out = HERE / "左_側視示意.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out)
