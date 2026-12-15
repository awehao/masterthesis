#!/usr/bin/env python3
"""第 23 頁右圖（QP 內 CBF 與原始雷射防護）的動畫版。

畫法與終點畫面同 產生避障幾何示意圖.py（依論文 3.4.4、3.4.5 節符號自繪，非量測資料）。
(a) 動態障礙物沿估測速度 v̂ 靠近、底盤預測位置往右前進：h_ℓ 變小時，底盤速度箭頭跟著縮短
    （CBF 讓接近速度隨 h_ℓ 變小而受限），底盤停在 h_ℓ>0 的一側；d̄ 隨兩者位置更新。
(b) 圓盤底盤沿輸出速度移動、逐漸靠近未追蹤物體的回波：離得遠時輸出＝輸入（兩箭頭重疊，只標「輸出」），
    間距 d_ℓ 變小後，朝回波方向 n_ℓ 的接近分量被截短，切向分量不變，底盤因此偏向切向滑過。
    底盤路徑由終點反推（每一步都依輸出速度移動），與箭頭一致；接近分量上限隨 d_ℓ 線性下降，為示意值。
播完的畫面＝原圖。播放順序：終點畫面（第一格）→ 起點 → 播放 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：右_避障限制幾何示意_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch, Rectangle

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import 動畫共用 as A                                                 # noqa: E402

FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"

INK, PURPLE, LAV, GRAY, ACC, PALE, OBJ = "#1f1530", "#5b3a9b", "#ede7f6", "#8a8494", "#840684", "#f7ecf6", "#dcd9e0"

# (a) 幾何（終點＝原圖）
O_F, P_F, RHO = np.array([1.97, 1.52]), np.array([0.45, 0.35]), 0.70
VDIR = np.array([2.58 - 2.88, 0.93 - 1.22]); VDIR /= np.linalg.norm(VDIR)
# (b) 幾何（終點＝原圖）
R, ECHO = 0.40, np.array([1.25, 0.70])


def nt(p):
    n = (ECHO - p) / np.linalg.norm(ECHO - p)
    return n, np.array([-n[1], n[0]])


N_F, T_F = nt(np.zeros(2))
VIN = 0.55 * N_F + 0.55 * (-T_F)                  # 輸入速度（世界座標固定）
D_F = np.linalg.norm(ECHO) - R


def vout_of(p):
    n, _ = nt(p)
    d = np.linalg.norm(ECHO - p) - R
    amax = 0.15 + 0.55 * np.clip((d - D_F) / 0.30, 0, 1)
    a = VIN @ n
    return VIN - max(0.0, a - amax) * n


def b_path(T=0.95, k=400):
    """由終點 (0,0) 依輸出速度反推回去，回傳由起點到終點的位置。"""
    dt = T / k
    p = np.zeros(2); pts = [p.copy()]
    for _ in range(k):
        p = p - vout_of(p) * dt
        pts.append(p.copy())
    return np.array(pts[::-1])


B_PATH = b_path()


def arrow(ax, p, q, color=INK, lw=1.2, ls="-", ms=9, style="-|>"):
    ax.add_patch(FancyArrowPatch(tuple(p), tuple(q), arrowstyle=style, mutation_scale=ms, lw=lw, color=color,
                                 linestyle=ls, shrinkA=0, shrinkB=0, zorder=5))


def panel_a(a, s):
    a.set_xlim(-0.20, 3.00); a.set_ylim(-0.35, 2.55)
    sh = (1 - s) * 0.32 * (-VDIR)                  # 障礙物還沒走到的位移
    a.add_patch(FancyBboxPatch((1.97 + sh[0], 1.47 + sh[1]), 0.60, 0.45, boxstyle="round,pad=0.01,rounding_size=0.07",
                               fc=OBJ, ec=GRAY, lw=1.0, zorder=2))
    a.text(2.30, 2.29, "動態障礙物", fontsize=9.5, color=INK, ha="center", va="bottom", zorder=8,
           bbox=dict(fc="white", ec="none", pad=0.6))       # 障礙物還在上方時，圈從字後面經過
    o = O_F + sh
    a.add_patch(Circle(o, RHO, fc=PALE, ec=ACC, lw=1.1, ls=(0, (4, 2.5)), zorder=1))
    for sx, sy in [(1.97, 1.52), (1.97, 1.80), (2.24, 1.47)]:
        a.plot(sx + sh[0], sy + sh[1], "o", ms=4.0, color=ACC, zorder=6)
    a.text(o[0] + 0.08, o[1] + 0.04, r"$o_{\ell,i}$", fontsize=11, color=ACC, ha="left", va="bottom", zorder=7)
    rq = o + RHO * np.array([np.cos(np.radians(135)), np.sin(np.radians(135))])
    a.plot([o[0], rq[0]], [o[1], rq[1]], color=ACC, lw=0.9, zorder=4)
    a.text(1.80 + sh[0], 1.86 + sh[1], r"$\rho_\ell$", fontsize=11, color=ACC, ha="center", va="center")
    a.text(2.20 + sh[0], 1.05 + sh[1], r"$h_\ell<0$", fontsize=10, color=ACC, ha="center", va="center")
    a.text(0.55, 1.40, r"$h_\ell>0$", fontsize=10, color=INK, ha="center", va="center")
    arrow(a, (2.88 + sh[0], 1.22 + sh[1]), (2.58 + sh[0], 0.93 + sh[1]), INK, 1.3)
    a.text(2.62 + sh[0], 0.83 + sh[1], r"$\hat v_{\ell,k}$", fontsize=11, color=INK, ha="left", va="top")
    # 底盤預測位置：速度隨 h 變小而變小
    x = 0.25 + 0.20 * (s - 0.25 * s * s) / 0.75
    L = 0.48 * (1.6 - 0.6 * s)
    p = np.array([x, P_F[1]])
    a.add_patch(Circle(p, 0.33, fc=LAV, ec=PURPLE, lw=1.1, zorder=3))
    a.plot(*p, "o", ms=3.4, color=PURPLE, zorder=6)
    a.text(p[0], p[1] - 0.06, r"$\bar p_{B,i}$", fontsize=11, color=PURPLE, ha="center", va="top", zorder=7)
    a.text(p[0] + 0.05, p[1] - 0.40, "底盤預測位置", fontsize=9.5, color=INK, ha="center", va="top")
    arrow(a, o, p, INK, 1.2)
    m = (o + p) / 2
    a.text(m[0] + 0.09, m[1] - 0.135, r"$\bar d_{\ell,i}$", fontsize=11, color=INK, ha="left", va="top")
    arrow(a, (p[0] + 0.35, p[1]), (p[0] + 0.35 + L, p[1]), PURPLE, 1.3)
    a.text(p[0] + 0.40 + L, p[1], "底盤速度", fontsize=9.5, color=PURPLE, ha="left", va="center")


def panel_b(b, s):
    b.set_xlim(-1.00, 2.20); b.set_ylim(-1.05, 1.85)
    i = int(round(s * (len(B_PATH) - 1)))
    p = B_PATH[i]
    n, t = nt(p)
    vout = vout_of(p) if s < 1 else 0.15 * N_F + 0.55 * (-T_F)
    vin = VIN
    b.add_patch(Circle(p, R, fc=LAV, ec=PURPLE, lw=1.1, zorder=3))
    b.text(p[0] - 0.12, p[1] - R - 0.06, "圓盤底盤", fontsize=9.5, color=INK, ha="center", va="top")
    b.add_patch(Rectangle((1.25, 0.45), 0.80, 1.10, fc=OBJ, ec=GRAY, lw=1.0, zorder=2))
    b.text(1.65, 1.62, "未追蹤物體", fontsize=9.5, color=INK, ha="center", va="bottom")
    for yy in np.linspace(0.55, 1.45, 5):
        b.plot(1.25, yy, marker="x", ms=4.0, mew=1.0, color=ACC, zorder=6)
    for xx in np.linspace(1.42, 1.95, 4):
        b.plot(xx, 0.45, marker="x", ms=4.0, mew=1.0, color=ACC, zorder=6)
    b.plot(*ECHO, marker="x", ms=7.0, mew=1.7, color=ACC, zorder=7)
    b.text(1.36, 0.70, r"回波 $\ell$", fontsize=9.5, color=ACC, ha="left", va="center", zorder=8)
    surf = p + R * n
    s1 = surf + 0.45 * n
    b.plot([surf[0], s1[0]], [surf[1], s1[1]], color=ACC, lw=5.5, alpha=0.30, solid_capstyle="butt", zorder=4)
    b.text(s1[0] + 0.06, s1[1] - 0.06, r"$d_{\mathrm{stop},\ell}$", fontsize=10.5, color=ACC, ha="left", va="top")
    off = 0.22 * t
    arrow(b, surf + off, ECHO + off, INK, 0.9, style="<|-|>", ms=6)
    for q in (surf, ECHO):
        b.plot([q[0] + 0.04 * t[0], q[0] + 0.27 * t[0]], [q[1] + 0.04 * t[1], q[1] + 0.27 * t[1]], color=GRAY, lw=0.6)
    mq = (surf + ECHO) / 2 + off + 0.05 * t
    b.text(mq[0], mq[1], r"$d_\ell$", fontsize=11, color=INK, ha="center", va="bottom")
    arrow(b, p, p + 0.34 * n, PURPLE, 1.2, ms=7)
    b.text(p[0] + 0.25, p[1] + 0.20, r"$n_\ell$", fontsize=11, color=PURPLE, ha="right", va="bottom")
    arrow(b, p, p + vin, GRAY, 1.1, ls=(0, (3, 2)))
    arrow(b, p, p + vout, PURPLE, 1.4)
    if np.linalg.norm(vin - vout) > 0.34:            # 兩箭頭分開後才標「輸入」，重疊時只標輸出
        b.text(p[0] + vin[0] + 0.10, p[1] + vin[1] - 0.02, "輸入", fontsize=9.5, color=GRAY, ha="left", va="center")
    b.text(p[0] + vout[0] + 0.07, p[1] + vout[1] + 0.02, "輸出", fontsize=9.5, color=PURPLE, ha="left", va="center")
    b.text(0.60, -0.82, "接近分量受限，切向不受限", fontsize=9.5, color=INK, ha="center", va="center")


def figure(s):
    fig, (a, b) = plt.subplots(1, 2, figsize=(4.75, 2.42), dpi=300)
    fig.subplots_adjust(left=0.01, right=0.99, top=0.99, bottom=0.10, wspace=0.06)
    for ax in (a, b):
        ax.set_aspect("equal")
        ax.axis("off")
    panel_a(a, s)
    panel_b(b, s)
    fig.text(0.255, 0.012, r"(a) $\mathrm{QP}$ 內 $\mathrm{CBF}$", fontsize=11, color=INK, ha="center", va="bottom")
    fig.text(0.745, 0.012, "(b) 原始雷射防護", fontsize=11, color=INK, ha="center", va="bottom")
    return fig


def main():
    print("(b) 起點", B_PATH[0].round(3), "終點", B_PATH[-1].round(3),
          "起點接近分量", round(float(VIN @ nt(B_PATH[0])[0]), 3), "終點輸出", vout_of(np.zeros(2)).round(3))
    seq = [1.0] * A.frames(2.0) + [0.0] * A.frames(0.5)
    seq += [round(v, 4) for v in A.ramp(3.6, 0.0, 1.0, ease=False)]
    A.build(HERE, "右_避障限制幾何示意_動畫", figure, seq, width_px=1200, colors=64)


if __name__ == "__main__":
    main()
