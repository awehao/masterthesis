#!/usr/bin/env python3
"""備用 5 左圖：底盤與手臂分工的俯視示意（12/12 重做）。
同一個移動中抓取，兩種分工：(a) 底盤偏離導航路徑靠近桌邊、手臂收短；(b) 底盤沿路徑前進、手臂伸長。
比例依模擬模型：底盤半徑約 0.30 m、手臂基座在中心往前 0.11 m；Lite 6 臂長約 0.44 m（加夾爪後末端約 0.6 m）。
只示意「分工由權重決定」這一個概念，不代表任何實驗結果。
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle, FancyArrowPatch

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()

INK, PURPLE, LAV, GRAY, ACC, OBJ = "#1f1530", "#5b3a9b", "#ede7f6", "#8a8494", "#840684", "#dcd9e0"
ARM = "#6b6573"
FS = 13

R = 0.30                   # 底盤半徑
TABLE_Y = 0.58             # 桌緣
CUP = np.array([1.90, 0.66])


def panel(ax, base_y, title, sub):
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_xlim(0.88, 2.98)
    ax.set_ylim(-0.50, 1.24)
    # 桌面
    ax.add_patch(Rectangle((1.45, TABLE_Y), 1.25, 0.42, fc=OBJ, ec=GRAY, lw=1.0, zorder=2))
    ax.text(2.64, TABLE_Y + 0.38, "桌面", fontsize=FS - 1, color=INK, ha="right", va="top")
    ax.add_patch(Circle(CUP, 0.045, fc=ACC, ec=ACC, zorder=6))
    ax.text(CUP[0] + 0.08, CUP[1] + 0.02, "目標物", fontsize=FS - 1, color=ACC, ha="left", va="center")
    # 導航路徑
    ax.plot([0.90, 2.97], [0, 0], color=GRAY, lw=1.1, ls=(0, (5, 3)), zorder=1)
    ax.text(0.92, -0.05, "導航路徑", fontsize=FS - 2, color=GRAY, ha="left", va="top")
    # 底盤軌跡：已走（實線）＋之後（淡虛線）
    xs = np.linspace(0.92, 2.95, 200)
    bump = base_y * np.exp(-((xs - CUP[0]) / 0.45) ** 2)
    past = xs <= CUP[0]
    ax.plot(xs[past], bump[past], color=PURPLE, lw=2.0, zorder=3)
    ax.plot(xs[~past], bump[~past], color=PURPLE, lw=1.2, ls=(0, (2, 2)), alpha=0.6, zorder=3)
    # 底盤（前進方向 +x）
    c = np.array([CUP[0] - 0.11, base_y])
    ax.add_patch(Circle(c, R, fc=LAV, ec=PURPLE, lw=1.2, zorder=4))
    ax.add_patch(FancyArrowPatch(c + [0.02, -0.17], c + [0.24, -0.17], arrowstyle="-|>", mutation_scale=9,
                                 color=PURPLE, lw=1.2, zorder=5))
    # 手臂：基座在中心往前 0.11 m，連到目標物
    b = c + [0.11, 0.0]
    ax.add_patch(Rectangle(b - 0.045, 0.09, 0.09, fc=ARM, ec=ARM, zorder=5))
    d = CUP - b
    L = np.hypot(*d)
    if L < 0.55:           # 收短時畫出彎折的手肘
        n = np.array([-d[1], d[0]]) / L
        elbow = b + d * 0.5 + n * 0.10
        pts = [b, elbow, CUP - d / L * 0.05]
    else:
        pts = [b, CUP - d / L * 0.05]
    ax.plot(*zip(*pts), color=ARM, lw=3.6, solid_capstyle="round", zorder=5)
    # 標題與說明
    ax.text(0.90, 1.22, title, fontsize=FS + 1, color=PURPLE, ha="left", va="top", weight="bold")
    ax.text(1.93, -0.34, sub, fontsize=FS, color=INK, ha="center", va="top")


fig, axs = plt.subplots(1, 2, figsize=(6.0, 2.55), dpi=300)
fig.subplots_adjust(left=0.0, right=1.0, top=1.0, bottom=0.0, wspace=0.04)
panel(axs[0], 0.20, "(a) 底盤多動", "底盤靠近桌邊，手臂收短")
panel(axs[1], 0.00, "(b) 手臂多動", "底盤沿路徑，手臂伸長")

out = HERE / "左_分工示意.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out)
