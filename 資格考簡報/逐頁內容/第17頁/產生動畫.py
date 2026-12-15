#!/usr/bin/env python3
"""第 17 頁右圖（論文圖 3.1 旋轉與角度主值）的動畫版。

畫法沿用論文圖程式（預口試論文/overleaf/figsrc/ch03/build_condensed_figures.py 的 rotation_comparison）。
動畫：(a) 一個方向由 150° 連續轉到 210°，跨過 180°；轉過 170°、190° 時留下原圖的實線、虛線兩個方向；
(b) 同一時間畫出角度主值，轉過 180° 時由 +π 跳到 −π（點虛線標出跳號處）。
12/15 Howard「跳變那邊希望呈現 MPC、GMPC 差別」→「我要的是從論文那個圖去改動畫」：轉完後在原圖上疊對照：
  (a) 170°（實線）與 190°（虛線）之間：紫色短弧＝GMPC 以相對旋轉算誤差，只差 20°；
      灰色虛線長弧＝MPC 角度主值直接相減，170 −（−170）＝340°，繞遠路；
  (b) 跳變處：灰字「MPC 直接相減：跟著跳 2π」（黑線＝角度主值，直接相減的誤差跟著跳）；
      紫實線＝GMPC 誤差 e_θ（參考領先 20°，全程 −20°、在 ±π 內、不跳），標「GMPC 誤差 e_θ：連續」。
  對照停留後回到原圖再循環。
播放順序：原圖（第一格）→ 回到起點 → 轉動 → 疊 (a) 對照 → 疊 (b) 對照 → 循環。
用法：/usr/bin/python3 產生動畫.py
輸出：右_旋轉與角度主值_動畫.gif／.mp4／_第一格.png
"""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FIG = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch03"
sys.path.insert(0, str(FIG)); sys.path.insert(0, str(HERE.parent))
import numpy as np                                                   # noqa: E402
from matplotlib.font_manager import FontProperties                   # noqa: E402
from matplotlib.patches import FancyArrowPatch                        # noqa: E402
from build_condensed_figures import GRAY, INK, arrow, path, plt, txt   # noqa: E402
import 動畫共用 as A                                                 # noqa: E402

ACC = "#840684"
GM = "#5b3a9b"                                                       # GMPC 對照用紫色
FP = FontProperties(fname=str(HERE.parents[2] / "預口試論文/overleaf/fonts/kaiu.ttf"))
FP.set_math_fontfamily("stix")


def _arc(ax, r, a0, a1, color, ls, lw=1.1):
    th = np.deg2rad(np.linspace(a0, a1, max(8, int(abs(a1 - a0) / 3))))
    path(ax, np.c_[r * np.cos(th), r * np.sin(th)], color=color, lw=lw, ls=ls, zorder=8)
    ax.add_patch(FancyArrowPatch((r * np.cos(th[-3]), r * np.sin(th[-3])), (r * np.cos(th[-1]), r * np.sin(th[-1])),
                                 arrowstyle="-|>", mutation_scale=7, lw=.8, color=color, shrinkA=0, shrinkB=0,
                                 zorder=9))


def figure(state):
    """state＝(u_now, ov)。u_now：進度 0–1（方向 150°+60°·u）；≥1 為原圖。ov：0 無對照、1 疊 (a)、2 疊 (a)(b)。"""
    u_now, ov = state
    full = u_now >= 1 - 1e-9
    ang_now = np.deg2rad(150 + 60 * u_now)
    fig = plt.figure(figsize=(5.8, 2.05))
    ax = fig.add_axes([.025, .16, .39, .76])
    ax.set_aspect("equal")
    t = np.linspace(0, 2 * np.pi, 200)
    ax.plot(np.cos(t), np.sin(t), color=GRAY, lw=.9)
    ax.plot([-1.18, 1.18], [0, 0], color=GRAY, lw=.5)
    ax.plot([0, 0], [-1.18, 1.18], color=GRAY, lw=.5)
    for deg, ls in [(170, "-"), (190, "--")]:
        if full or ang_now >= np.deg2rad(deg):
            angle = np.deg2rad(deg)
            pt = np.array([np.cos(angle), np.sin(angle)])
            path(ax, [[0, 0], pt], ls=ls, lw=1.2)
            ax.plot(*pt, marker="o", color=INK, ms=4)
    if full:
        theta = np.deg2rad(np.linspace(152, 208, 60))
        path(ax, np.c_[1.12 * np.cos(theta), 1.12 * np.sin(theta)], lw=1.25)
        arrow(ax, (1.12 * np.cos(theta[-3]), 1.12 * np.sin(theta[-3])),
              (1.12 * np.cos(theta[-1]), 1.12 * np.sin(theta[-1])))
    else:
        a_end = max(np.rad2deg(ang_now), 152.5)
        theta = np.deg2rad(np.linspace(152, a_end, 60))
        path(ax, np.c_[1.12 * np.cos(theta), 1.12 * np.sin(theta)], lw=1.25)
        pt = np.array([np.cos(ang_now), np.sin(ang_now)])
        path(ax, [[0, 0], pt], color=ACC, lw=1.0, zorder=9)
        ax.plot(*pt, marker="o", color=ACC, ms=5.2, zorder=10)
    if ov >= 1:                                                       # (a) 對照：GMPC 短弧 20°、MPC 長弧 340°
        _arc(ax, .62, 170, 190, GM, "-", lw=1.3)
        txt(ax, -.64, .40, "20°", 10, color=GM)
        _arc(ax, .40, 170, -170, GRAY, (0, (3, 1.8)))
        txt(ax, .60, -.20, "340°", 10, color=GRAY)
    txt(ax, 0, -1.38, "(a)", 12)
    ax.set(xlim=(-1.5, 1.4), ylim=(-1.58, 1.4))
    ax.axis("off")

    ax = fig.add_axes([.56, .24, .405, .62])
    u = np.linspace(0, 1, 200)
    true = np.deg2rad(150 + 60 * u)
    wrapped = (true + np.pi) % (2 * np.pi) - np.pi
    cut = np.where(np.abs(np.diff(wrapped)) > np.pi)[0][0]
    m = u <= u_now + 1e-12
    seg1 = np.arange(len(u)) <= cut
    for sel in (seg1 & m, ~seg1 & m):
        if sel.sum() > 1:
            ax.plot(u[sel], wrapped[sel], color=INK, lw=1.4)
    if full or u_now >= .5:
        ax.plot([.5, .5], [-np.pi, np.pi], color=GRAY, ls=":", lw=.8)
    if ov >= 2:                                                       # (b) 對照：跳變處
        # 12/15 Howard「旋轉連續一直往上畫很奇怪」：GMPC 沒有一直累加的角度（那是角度展開 unwrap），
        # 它算的是相對旋轉的誤差 e_θ＝log(R_r^T R_B)，連續、留在 ±π 內 ⇒ 紫線畫誤差（參考領先 20°，e_θ＝−20°）
        ax.plot([0, 1], [np.deg2rad(-20)] * 2, color=GM, lw=1.4, zorder=5)
        txt(ax, .76, -1.25, r"GMPC 誤差 $e_\theta$" + "\n連續、不跳", 10, fontproperties=FP, color=GM,
            linespacing=1.3)
        txt(ax, .46, 1.05, "MPC 直接相減\n" + r"跟著跳 $2\pi$", 10, fontproperties=FP, color=GRAY, ha="right",
            linespacing=1.3)
    if not full:
        w_now = (ang_now + np.pi) % (2 * np.pi) - np.pi
        ax.plot(u_now, w_now, marker="o", color=ACC, ms=5.2, zorder=10, clip_on=False)
    ax.set(xlim=(0, 1), ylim=(-3.7, 3.7), xticks=[],
           yticks=[-np.pi, 0, np.pi], yticklabels=[r"$-\pi$", "$0$", r"$\pi$"])
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(labelsize=12)
    txt(ax, .5, -.18, "(b)", size=12, transform=ax.transAxes)
    return fig


def main():
    seq = [(1.0, 0)] * A.frames(2.0) + [(0.0, 0)] * A.frames(0.5)
    seq += [(round(v, 4), 0) for v in A.ramp(3.6, 0.0, 0.995, ease=False)]
    seq += [(1.0, 0)] * A.frames(0.6) + [(1.0, 1)] * A.frames(1.6) + [(1.0, 2)] * A.frames(3.6)
    A.build(HERE, "右_旋轉與角度主值_動畫", figure, seq)


if __name__ == "__main__":
    main()
