#!/usr/bin/env python3
"""第 23 頁右圖：QP 內 CBF 與原始雷射防護的幾何示意（依論文 3.4.4、3.4.5 節的符號，非量測資料）。
(a) 預測第 i 步：底盤預測中心 p̄_B,i 須在障礙表面樣本 o_ℓ 的半徑 ρ_ℓ（含底盤尺寸與裕度）之外，d̄ = p̄_B − o。
(b) 原始雷射防護：圓盤底盤朝回波方向 n_ℓ 的間距 d_ℓ；接近分量受停止距離限制，切向分量不受限。
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch, Rectangle

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"

INK, PURPLE, LAV, GRAY, ACC, PALE, OBJ = "#1f1530", "#5b3a9b", "#ede7f6", "#8a8494", "#840684", "#f7ecf6", "#dcd9e0"


def arrow(ax, p, q, color=INK, lw=1.2, ls="-", ms=9, style="-|>"):
    ax.add_patch(FancyArrowPatch(tuple(p), tuple(q), arrowstyle=style, mutation_scale=ms, lw=lw, color=color,
                                 linestyle=ls, shrinkA=0, shrinkB=0, zorder=5))


fig, (a, b) = plt.subplots(1, 2, figsize=(4.75, 2.42), dpi=300)
fig.subplots_adjust(left=0.01, right=0.99, top=0.99, bottom=0.10, wspace=0.06)
for ax in (a, b):
    ax.set_aspect("equal")
    ax.axis("off")

# ---------------- (a) QP 內 CBF（預測第 i 步）
a.set_xlim(-0.20, 3.00); a.set_ylim(-0.35, 2.55)
a.add_patch(FancyBboxPatch((1.97, 1.47), 0.60, 0.45, boxstyle="round,pad=0.01,rounding_size=0.07",
                           fc=OBJ, ec=GRAY, lw=1.0, zorder=2))
a.text(2.30, 2.29, "動態障礙物", fontsize=9.5, color=INK, ha="center", va="bottom")
o = np.array([1.97, 1.52])
rho = 0.70
a.add_patch(Circle(o, rho, fc=PALE, ec=ACC, lw=1.1, ls=(0, (4, 2.5)), zorder=1))
for sx, sy in [(1.97, 1.52), (1.97, 1.80), (2.24, 1.47)]:
    a.plot(sx, sy, "o", ms=4.0, color=ACC, zorder=6)
a.text(o[0] + 0.08, o[1] + 0.04, r"$o_{\ell,i}$", fontsize=11, color=ACC, ha="left", va="bottom", zorder=7)
rq = o + rho * np.array([np.cos(np.radians(135)), np.sin(np.radians(135))])
a.plot([o[0], rq[0]], [o[1], rq[1]], color=ACC, lw=0.9, zorder=4)
a.text(1.80, 1.86, r"$\rho_\ell$", fontsize=11, color=ACC, ha="center", va="center")
a.text(2.20, 1.05, r"$h_\ell<0$", fontsize=10, color=ACC, ha="center", va="center")
a.text(0.55, 1.40, r"$h_\ell>0$", fontsize=10, color=INK, ha="center", va="center")
# 障礙速度
arrow(a, (2.88, 1.22), (2.58, 0.93), INK, 1.3)
a.text(2.62, 0.83, r"$\hat v_{\ell,k}$", fontsize=11, color=INK, ha="left", va="top")
# 底盤預測位置
p = np.array([0.45, 0.35])
a.add_patch(Circle(p, 0.33, fc=LAV, ec=PURPLE, lw=1.1, zorder=3))
a.plot(*p, "o", ms=3.4, color=PURPLE, zorder=6)
a.text(p[0], p[1] - 0.06, r"$\bar p_{B,i}$", fontsize=11, color=PURPLE, ha="center", va="top", zorder=7)
a.text(p[0] + 0.05, p[1] - 0.40, "底盤預測位置", fontsize=9.5, color=INK, ha="center", va="top")
arrow(a, o, p, INK, 1.2)
a.text(1.30, 0.80, r"$\bar d_{\ell,i}$", fontsize=11, color=INK, ha="left", va="top")
arrow(a, (0.80, 0.35), (1.28, 0.35), PURPLE, 1.3)
a.text(1.33, 0.35, "底盤速度", fontsize=9.5, color=PURPLE, ha="left", va="center")

# ---------------- (b) 原始雷射防護
b.set_xlim(-1.00, 2.20); b.set_ylim(-1.05, 1.85)
R = 0.40
b.add_patch(Circle((0, 0), R, fc=LAV, ec=PURPLE, lw=1.1, zorder=3))
b.text(-0.12, -R - 0.06, "圓盤底盤", fontsize=9.5, color=INK, ha="center", va="top")
b.add_patch(Rectangle((1.25, 0.45), 0.80, 1.10, fc=OBJ, ec=GRAY, lw=1.0, zorder=2))
b.text(1.65, 1.62, "未追蹤物體", fontsize=9.5, color=INK, ha="center", va="bottom")
for yy in np.linspace(0.55, 1.45, 5):
    b.plot(1.25, yy, marker="x", ms=4.0, mew=1.0, color=ACC, zorder=6)
for xx in np.linspace(1.42, 1.95, 4):
    b.plot(xx, 0.45, marker="x", ms=4.0, mew=1.0, color=ACC, zorder=6)
echo = np.array([1.25, 0.70])
b.plot(*echo, marker="x", ms=7.0, mew=1.7, color=ACC, zorder=7)
b.text(1.36, 0.70, r"回波 $\ell$", fontsize=9.5, color=ACC, ha="left", va="center", zorder=8)
n = echo / np.linalg.norm(echo)
t = np.array([-n[1], n[0]])
surf = R * n
# 停止距離帶
s1 = surf + 0.45 * n
b.plot([surf[0], s1[0]], [surf[1], s1[1]], color=ACC, lw=5.5, alpha=0.30, solid_capstyle="butt", zorder=4)
b.text(s1[0] + 0.06, s1[1] - 0.06, r"$d_{\mathrm{stop},\ell}$", fontsize=10.5, color=ACC, ha="left", va="top")
# d_ℓ 尺寸線（往法向一側平移）
off = 0.22 * t
arrow(b, surf + off, echo + off, INK, 0.9, style="<|-|>", ms=6)
for q in (surf, echo):
    b.plot([q[0] + 0.04 * t[0], q[0] + 0.27 * t[0]], [q[1] + 0.04 * t[1], q[1] + 0.27 * t[1]], color=GRAY, lw=0.6)
mq = (surf + echo) / 2 + off + 0.05 * t
b.text(mq[0], mq[1], r"$d_\ell$", fontsize=11, color=INK, ha="center", va="bottom")
# n_ℓ
arrow(b, (0, 0), 0.34 * n, PURPLE, 1.2, ms=7)
b.text(0.25, 0.20, r"$n_\ell$", fontsize=11, color=PURPLE, ha="right", va="bottom")
# 速度：輸入與輸出（接近分量受限、切向保留）
vin = 0.55 * n + 0.55 * (-t)
vout = 0.15 * n + 0.55 * (-t)
arrow(b, (0, 0), vin, GRAY, 1.1, ls=(0, (3, 2)))
arrow(b, (0, 0), vout, PURPLE, 1.4)
b.text(vin[0] + 0.10, vin[1] - 0.02, "輸入", fontsize=9.5, color=GRAY, ha="left", va="center")
b.text(vout[0] + 0.07, vout[1] + 0.02, "輸出", fontsize=9.5, color=PURPLE, ha="left", va="center")
b.text(0.60, -0.82, "接近分量受限，切向不受限", fontsize=9.5, color=INK, ha="center", va="center")

fig.text(0.255, 0.012, r"(a) $\mathrm{QP}$ 內 $\mathrm{CBF}$", fontsize=11, color=INK, ha="center", va="bottom")
fig.text(0.745, 0.012, "(b) 原始雷射防護", fontsize=11, color=INK, ha="center", va="bottom")
out = HERE / "右_避障限制幾何示意.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out)
