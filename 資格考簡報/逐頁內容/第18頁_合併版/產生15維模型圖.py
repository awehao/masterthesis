#!/usr/bin/env python3
"""第 18 頁合併版：15 維增廣預測模型的分塊矩陣展開式（照論文 Overleaf 版式 eq:ch3_augmented_prediction_dynamics）。
12/17 Howard「你沒有寫出 15 維模型」⇒ 把 ζ_{k+1}=F_kζ_k+G_ku_k+d_k 的 F_k、G_k、d_k 分塊寫出，
矩陣下方標 ζ_{k+1}、F_k、ζ_k、G_k、u_k、d_k 對應精簡式。本機沒有 LaTeX，括號與格位由 matplotlib 排；
數學字型與其他公式圖相同（mathtext STIX），以投影片實際尺寸輸出（字級即投影片 pt）。"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"
INK, PURPLE = "#000000", "#5b3a9b"
DPI = 300
FS = 18              # 投影片上的字級（pt）
RH = 0.31            # 矩陣列距（吋）
GAP = 0.16           # 矩陣欄距（吋）
BR = 0.07            # 括號橫勾長（吋）
PAD = 0.05           # 括號與內容間距

W, H = 6.25, 1.28
fig = plt.figure(figsize=(W, H), dpi=DPI)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")
rend = fig.canvas.get_renderer()
YC = 0.78            # 矩陣中心線
YL = 0.10            # 下方標籤


def width(s, fs=FS):
    t = ax.text(0, 0, s, fontsize=fs)
    w = t.get_window_extent(rend).width / DPI
    t.remove()
    return w


def bracket(x, ytop, ybot, side):
    d = BR if side == "l" else -BR
    ax.plot([x + d, x, x, x + d], [ytop, ytop, ybot, ybot], color=INK, lw=1.1, solid_capstyle="butt")


def matrix(x, rows, sub=None, label=None):
    """rows：每列為字串串列（mathtext）；回傳右緣 x。2 列向量置中於 3 列高度。"""
    nr, nc = len(rows), len(rows[0])
    cw = [max(width(r[j]) for r in rows) for j in range(nc)]
    inner = sum(cw) + GAP * (nc - 1)
    h = nr * RH
    ytop, ybot = YC + h / 2, YC - h / 2
    bracket(x, ytop, ybot, "l")
    cx = x + PAD + BR * 0.3
    for j in range(nc):
        for i, r in enumerate(rows):
            yy = ytop - (i + 0.5) * RH
            ax.text(cx + cw[j] / 2, yy, r[j], fontsize=FS, color=INK, ha="center", va="center")
        cx += cw[j] + GAP
    xr = x + PAD + BR * 0.3 + inner + PAD + BR * 0.3
    bracket(xr, ytop, ybot, "r")
    if sub:
        ax.text(xr + 0.02, ybot + 0.02, sub, fontsize=FS * 0.72, color=INK, ha="left", va="center")
        xr += width(sub, FS * 0.72) + 0.02
    if label:
        ax.text((x + xr) / 2, YL, label, fontsize=13, color=PURPLE, ha="center", va="center")
    return xr


def op(x, s):
    w = width(s)
    ax.text(x + 0.07 + w / 2, YC, s, fontsize=FS, color=INK, ha="center", va="center")
    return x + 0.14 + w


x = 0.02
x = matrix(x, [[r"$e_B$"], [r"$q_a$"], [r"$s_a$"]], sub=r"$k\!+\!1$", label=r"$\zeta_{k+1}$")
x = op(x, r"$=$")
x = matrix(x, [[r"$A_{B,k}$", r"$0$", r"$0$"], [r"$0$", r"$A_q$", r"$A_s$"], [r"$0$", r"$0$", r"$I_6$"]],
           label=r"$F_k\;(15\times15)$")
x = matrix(x + 0.04, [[r"$e_B$"], [r"$q_a$"], [r"$s_a$"]], sub=r"$k$", label=r"$\zeta_k$")
x = op(x, r"$+$")
x = matrix(x, [[r"$\Delta t\,I_3$", r"$0$"], [r"$0$", r"$B_a$"], [r"$0$", r"$\Delta t\,I_6$"]], label=r"$G_k\;(15\times9)$")
x = matrix(x + 0.04, [[r"$\delta\xi$"], [r"$u_a$"]], sub=r"$k$", label=r"$u_k$")
x = op(x, r"$+$")
x = matrix(x, [[r"$0$"], [r"$c_a$"], [r"$0$"]], label=r"$d_k$")
print(f"右緣 {x:.2f} 吋（畫布 {W}）")
assert x < W - 0.02, "超出畫布"
fig.savefig(HERE / "式5_15維增廣模型.png", dpi=DPI, facecolor="white")
print(HERE / "式5_15維增廣模型.png")
