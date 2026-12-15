#!/usr/bin/env python3
"""第 17 頁：用 GMPC 幾何誤差之後的對照圖（12/15 Howard：「做一個 gmpc 後它會怎麼樣的比較圖，跟原本那個一樣」
→「我想要跟原本的一樣 π −π」）。

版面、尺寸、畫風、縱軸（−π、0、π）都同論文圖 3.1（build_condensed_figures.py 的 rotation_comparison：
5.8 × 2.05 in、400 dpi、黑灰單色）。情境也同原圖：實際航向 θ_B 由 150° 轉到 210°（跨過 180°），參考方向 θ_r 領先 20°。
(a) 圖中時刻 θ_B = 170°（實線）、θ_r = 190°（虛線），與原圖 (a) 兩條線相同；圓外弧為幾何誤差 e_θ（由參考轉到實際）；
    圓內灰色虛線弧為角度主值直接相減（一般 MPC 不處理跳號時）的誤差：此時 +340°，在圓上繞遠路（12/15 Howard 要求左圖也對照）。
(b) 12/15 Howard「跳變那邊希望呈現的是 MPC、GMPC 差別」：改成兩種誤差直接對照（原本是航向主值 vs e_θ）。
    灰虛線＝MPC 誤差（角度主值直接相減 wrap(θ_B) − wrap(θ_r)）：θ_r 先跨 180° 時由 −20° 跳到 +340°，
    θ_B 也跨過後再跳回 −20°（跳變幅度 2π，所以縱軸加到 2π）；
    黑實線＝GMPC 幾何誤差 e_θ（E_B = X_r⁻¹X_B 取 log 的旋轉分量）：全程 −20°，連續不跳；沒跨 ±π 時兩條重合。
    兩個圓點標出 (a) 的時刻。示意圖，非量測資料。
同時輸出動畫版（兩方向一起轉、曲線同步畫出，播完＝靜態圖）。
用法：/usr/bin/python3 產生GMPC比較圖.py
輸出：右_GMPC幾何誤差比較.png；右_GMPC幾何誤差比較_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FIG = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch03"
sys.path.insert(0, str(FIG)); sys.path.insert(0, str(HERE.parent))
import numpy as np                                                   # noqa: E402
from matplotlib.font_manager import FontProperties                   # noqa: E402
from matplotlib.patches import FancyArrowPatch                        # noqa: E402
from build_condensed_figures import GRAY, INK, path, plt, txt        # noqa: E402
import 動畫共用 as A                                                 # noqa: E402

LEAD = np.deg2rad(20)
FP = FontProperties(fname=str(HERE.parents[2] / "預口試論文/overleaf/fonts/kaiu.ttf"))
FP.set_math_fontfamily("stix")                                       # 中文標楷、數學 STIX
U_SNAP = 1 / 3                                                       # (a) 的時刻：θ_B = 170°、θ_r = 190°


def th_b(u):
    return np.deg2rad(150 + 60 * u)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def curves(u):
    tb = th_b(u); tr = tb + LEAD
    return wrap(tb) - wrap(tr), wrap(tb - tr)                         # MPC 主值直接相減、GMPC 幾何誤差


def figure(u_now):
    """u_now＝None：靜態圖（(a) 為 U_SNAP 時刻、曲線完整）；否則 0–1 播放進度。"""
    full = u_now is None
    u_a = U_SNAP if full else u_now
    fig = plt.figure(figsize=(5.8, 2.05))
    ax = fig.add_axes([.025, .16, .39, .76])
    ax.set_aspect("equal")
    t = np.linspace(0, 2 * np.pi, 200)
    ax.plot(np.cos(t), np.sin(t), color=GRAY, lw=.9)
    ax.plot([-1.18, 1.18], [0, 0], color=GRAY, lw=.5)
    ax.plot([0, 0], [-1.18, 1.18], color=GRAY, lw=.5)
    tb = th_b(u_a); tr = tb + LEAD
    for ang, ls in [(tb, "-"), (tr, "--")]:
        pt = np.array([np.cos(ang), np.sin(ang)])
        path(ax, [[0, 0], pt], ls=ls, lw=1.2)
        ax.plot(*pt, marker="o", color=INK, ms=4)
    arc = np.linspace(tr, tb, 30)                                     # 由參考轉到實際：幾何誤差（圓外，同原圖旋轉弧位置）
    r = 1.13
    path(ax, np.c_[r * np.cos(arc), r * np.sin(arc)], lw=1.1)
    ax.add_patch(FancyArrowPatch((r * np.cos(arc[-4]), r * np.sin(arc[-4])), (r * np.cos(arc[-1]), r * np.sin(arc[-1])),
                                 arrowstyle="-|>", mutation_scale=8, lw=.85, color=INK, shrinkA=0, shrinkB=0, zorder=8))
    mid = (tr + tb) / 2
    txt(ax, 1.36 * np.cos(mid), 1.36 * np.sin(mid), r"$e_\theta$", 12)
    for ang, lab, dy in [(tb, r"$\theta_B$", .17), (tr, r"$\theta_r$", -.17)]:
        txt(ax, .62 * np.cos(ang), .62 * np.sin(ang) + dy, lab, 11)
    # 12/15 Howard「左圖也要秀出 MPC 的參考」：圓內灰色虛線弧＝角度主值直接相減的誤差（一般 MPC 不處理跳號時），
    # θ_r 跨過 180° 被記成負角後，相減得 +340°，在圓上繞遠路；未跨時與 e_θ 相同（−20°）
    naive = wrap(tb) - wrap(tr)
    ri = .40
    arc_n = np.linspace(tr, tr + naive, max(8, int(abs(np.rad2deg(naive)) / 3)))
    path(ax, np.c_[ri * np.cos(arc_n), ri * np.sin(arc_n)], color=GRAY, lw=1.1, ls=(0, (3, 1.8)))
    ax.add_patch(FancyArrowPatch((ri * np.cos(arc_n[-3]), ri * np.sin(arc_n[-3])),
                                 (ri * np.cos(arc_n[-1]), ri * np.sin(arc_n[-1])), arrowstyle="-|>",
                                 mutation_scale=7, lw=.8, color=GRAY, shrinkA=0, shrinkB=0, zorder=8))
    if abs(naive) > np.pi:
        txt(ax, .58, -.20, f"{np.rad2deg(naive):.0f}°", 10.5, color=GRAY)
    txt(ax, 0, -1.38, "(a)", 12)
    ax.set(xlim=(-1.5, 1.4), ylim=(-1.58, 1.4))
    ax.axis("off")

    ax = fig.add_axes([.56, .24, .405, .62])
    u = np.linspace(0, 1, 1201)
    mpc, geo = curves(u)
    m = np.ones_like(u, bool) if full else (u <= u_now + 1e-12)
    if m.sum() > 1:
        ax.plot(u[m], geo[m], color=INK, lw=1.5, zorder=4)
    cut = np.where(np.abs(np.diff(mpc)) > np.pi)[0]
    for sg in np.split(np.arange(len(u)), cut + 1):
        sel = sg[m[sg]]
        if len(sel) > 1:
            ax.plot(u[sel], mpc[sel], color=GRAY, lw=1.3, ls=(0, (4, 2)), zorder=5)
    for c in cut:                                                     # 跳變處：點線連接
        if m[c + 1]:
            ax.plot([u[c + 1]] * 2, [mpc[c], mpc[c + 1]], color=GRAY, ls=":", lw=.8, zorder=3)
    us = U_SNAP if full else u_now
    m_s, g_s = curves(us)
    ax.plot(us, m_s, "o", ms=4.4, mfc="white", mec=GRAY, mew=1.0, zorder=6, clip_on=False)
    ax.plot(us, g_s, "o", ms=4.4, color=INK, zorder=6, clip_on=False)
    if True:                                                          # 標籤播放中也顯示，才看得出哪條是 MPC、哪條是 GMPC
        txt(ax, .335, 6.95, "MPC：主值直接相減", 11, fontproperties=FP, color=GRAY)
        txt(ax, .71, -1.45, r"GMPC：幾何誤差 $e_\theta$", 11, fontproperties=FP)
    ax.set(xlim=(0, 1), ylim=(-3.7, 7.7), xticks=[],
           yticks=[-np.pi, 0, np.pi, 2 * np.pi], yticklabels=[r"$-\pi$", "$0$", r"$\pi$", r"$2\pi$"])
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(labelsize=12)
    txt(ax, .5, -.18, "(b)", size=12, transform=ax.transAxes)
    return fig


def main():
    f = figure(None)
    out = HERE / "右_GMPC幾何誤差比較.png"
    f.savefig(out, dpi=400, facecolor="white")
    plt.close(f)
    print(out, "(a) 時刻 MPC 直接相減 / GMPC 幾何誤差（度）：", [round(float(np.rad2deg(e)), 1) for e in curves(U_SNAP)])
    seq = [None] * A.frames(2.0) + [0.0] * A.frames(0.5)
    seq += [round(v, 4) for v in A.ramp(3.6, 0.0, 0.995, ease=False)]
    A.build(HERE, "右_GMPC幾何誤差比較_動畫", figure, seq)


if __name__ == "__main__":
    main()
