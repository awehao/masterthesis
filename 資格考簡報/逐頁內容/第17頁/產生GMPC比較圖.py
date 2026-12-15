#!/usr/bin/env python3
"""第 17 頁：GMPC 幾何誤差與角度主值相減的比較圖（12/15 Howard：「做一個 gmpc 後它會怎麼樣的比較圖，跟原本那個一樣」）。

版面、尺寸、畫風同論文圖 3.1（build_condensed_figures.py 的 rotation_comparison：5.8 × 2.05 in、400 dpi、黑灰單色）。
情境同原圖：參考方向 θ_r 由 150° 轉到 210°（跨過 180°），實際方向 θ_B 落後 20°。
(a) 圖中時刻 θ_r = 190°（虛線）、θ_B = 170°（實線）：兩方向在圓上只差 20°，弧線為幾何誤差 e_θ。
(b) 航向誤差隨時間：
    灰虛線＝角度主值直接相減 wrap(θ_B) − wrap(θ_r)：θ_r 先跨過 180° 時跳成 +340°，θ_B 也跨過後才跳回 −20°；
    黑實線＝GMPC 幾何誤差 e_θ（式中 E_B = X_r⁻¹X_B 取 log 的旋轉分量，等於兩方向的相對旋轉，取主值）：全程 −20°，連續。
    兩個圓點標出 (a) 的時刻。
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

LAG = np.deg2rad(20)
FP = FontProperties(fname=str(HERE.parents[2] / "預口試論文/overleaf/fonts/kaiu.ttf"))
FP.set_math_fontfamily("stix")                                       # 中文標楷、數學 STIX
U_SNAP = 2 / 3                                                       # (a) 的時刻：θ_r = 190°、θ_B = 170°


def th_r(u):
    return np.deg2rad(150 + 60 * u)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def errors(u):
    tr, tb = th_r(u), th_r(u) - LAG
    return wrap(tb) - wrap(tr), wrap(tb - tr)                         # 直接相減、幾何誤差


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
    tr, tb = th_r(u_a), th_r(u_a) - LAG
    for ang, ls in [(tb, "-"), (tr, "--")]:
        pt = np.array([np.cos(ang), np.sin(ang)])
        path(ax, [[0, 0], pt], ls=ls, lw=1.2)
        ax.plot(*pt, marker="o", color=INK, ms=4)
    arc = np.linspace(tr, tb, 30)                                     # 由參考轉到實際：幾何誤差（畫在圓外，同原圖旋轉弧位置）
    r = 1.13
    path(ax, np.c_[r * np.cos(arc), r * np.sin(arc)], lw=1.1)
    ax.add_patch(FancyArrowPatch((r * np.cos(arc[-4]), r * np.sin(arc[-4])), (r * np.cos(arc[-1]), r * np.sin(arc[-1])),
                                 arrowstyle="-|>", mutation_scale=8, lw=.85, color=INK, shrinkA=0, shrinkB=0, zorder=8))
    mid = (tr + tb) / 2
    txt(ax, 1.36 * np.cos(mid), 1.36 * np.sin(mid), r"$e_\theta$", 12)
    for ang, lab, dy in [(tb, r"$\theta_B$", .17), (tr, r"$\theta_r$", -.17)]:
        txt(ax, .62 * np.cos(ang), .62 * np.sin(ang) + dy, lab, 11)
    txt(ax, 0, -1.38, "(a)", 12)
    ax.set(xlim=(-1.5, 1.4), ylim=(-1.58, 1.4))
    ax.axis("off")

    ax = fig.add_axes([.56, .24, .405, .62])
    u = np.linspace(0, 1, 601)
    naive, geo = errors(u)
    m = np.ones_like(u, bool) if full else (u <= u_now + 1e-12)
    jumps = np.where(np.abs(np.diff(naive)) > np.pi)[0]
    segs = np.split(np.arange(len(u)), jumps + 1)
    for sg in segs:
        sel = sg[m[sg]]
        if len(sel) > 1:
            ax.plot(u[sel], naive[sel], color=GRAY, lw=1.3, ls=(0, (4, 2)))
    for j in jumps:
        if full or u[j] <= u_now:
            ax.plot([u[j], u[j]], [naive[j], naive[j + 1]], color=GRAY, ls=":", lw=.8)
    if m.sum() > 1:
        ax.plot(u[m], geo[m], color=INK, lw=1.5)
    if full:
        n_s, g_s = errors(U_SNAP)
        ax.plot(U_SNAP, n_s, "o", ms=4.2, mfc="white", mec=GRAY, mew=1.0, zorder=6)
        ax.plot(U_SNAP, g_s, "o", ms=4.2, color=INK, zorder=6)
        txt(ax, .66, 4.9, "主值直接相減", 11, fontproperties=FP, color=GRAY)
        txt(ax, .36, .66, r"幾何誤差 $e_\theta$（GMPC）", 11, fontproperties=FP,
            bbox=dict(fc="white", ec="none", pad=.6))
    else:
        n_s, g_s = errors(u_now)
        ax.plot(u_now, n_s, "o", ms=4.6, mfc="white", mec=GRAY, mew=1.1, zorder=6, clip_on=False)
        ax.plot(u_now, g_s, "o", ms=4.6, color=INK, zorder=6, clip_on=False)
    ax.set(xlim=(0, 1), ylim=(-1.2, 7.0), xticks=[],
           yticks=[0, np.pi, 2 * np.pi], yticklabels=["$0$", r"$\pi$", r"$2\pi$"])
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(labelsize=12)
    txt(ax, .5, -.18, "(b)", size=12, transform=ax.transAxes)
    return fig


def main():
    f = figure(None)
    out = HERE / "右_GMPC幾何誤差比較.png"
    f.savefig(out, dpi=400, facecolor="white")
    plt.close(f)
    print(out, "主值相減 / 幾何誤差（度）於 (a) 時刻：", [round(float(np.rad2deg(e)), 1) for e in errors(U_SNAP)])
    seq = [None] * A.frames(2.0) + [0.0] * A.frames(0.5)
    seq += [round(v, 4) for v in A.ramp(3.6, 0.0, 1.0, ease=False)]
    A.build(HERE, "右_GMPC幾何誤差比較_動畫", figure, seq)


if __name__ == "__main__":
    main()
