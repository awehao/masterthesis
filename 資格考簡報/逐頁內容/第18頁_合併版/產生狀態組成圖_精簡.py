#!/usr/bin/env python3
"""第 18 頁合併版：增廣狀態（15 維）與控制輸入（9 維）組成，兩列橫排精簡版。
12/17 Howard「第 18 我想要的是運動學公式跟增廣公式」⇒ 左側改回運動學三式＋增廣式，下面接這張組成圖。
配色與原第 18 頁右_增廣狀態組成.png 相同；方塊寬度與維度成正比。"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"

PURPLE, INK, SUB = "#5b3a9b", "#1f1530", "#4a3b66"
BASE, ARM, SET = "#ede7f6", "#d1c4e9", "#b39ddb"   # 底盤、實際關節、設定點

W, H = 6.2, 1.16
fig = plt.figure(figsize=(W, H), dpi=300)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")

xl, xb, bh = 0.02, 1.42, 0.50
unit = (W - xb - 0.03) / 15                # 寬度與維度成正比


def row(y, title, dim_label, blocks):
    ax.text(xl, y + bh * 0.68, title, ha="left", va="center", fontsize=13, color=INK)
    ax.text(xl, y + bh * 0.22, dim_label, ha="left", va="center", fontsize=13, color=INK)
    x = xb
    for dim, fc, math, name in blocks:
        w = dim * unit
        ax.add_patch(Rectangle((x, y), w, bh, fc=fc, ec=PURPLE, lw=1.2))
        ax.text(x + w / 2, y + bh * 0.70, math, ha="center", va="center", fontsize=13, color=INK)
        ax.text(x + w / 2, y + bh * 0.26, name, ha="center", va="center", fontsize=11, color=SUB)
        x += w


row(0.62, "預測狀態", r"$\zeta_k\in\mathbb{R}^{15}$",
    [(3, BASE, r"$e_B$", "底盤誤差"), (6, ARM, r"$q_a$", "實際關節位置"), (6, SET, r"$s_a$", "關節設定點")])
row(0.04, "控制輸入", r"$u_k\in\mathbb{R}^{9}$",
    [(3, BASE, r"$\delta\xi$", "底盤速度偏差"), (6, SET, r"$u_a$", "設定點變化率")])
fig.savefig(HERE / "狀態組成_精簡.png", dpi=300, facecolor="white")
print(HERE / "狀態組成_精簡.png")
