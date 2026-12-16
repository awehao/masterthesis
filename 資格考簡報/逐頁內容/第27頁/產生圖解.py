#!/usr/bin/env python3
"""第 27 頁（新第 26 頁）兩組公式改圖解（12/16 Howard「那一頁的公式太難，可以用什麼圖解取代」）。

12/16 Howard 看第一版「不太好懂」→ 改成最少元素：
左_在途命令前推圖解.png：一條時間帶三段（已執行｜已送出還沒生效 0.08 s｜QP 規劃的新命令），弧形箭頭＝先把中間那段走完。
左_TCP積分補償圖解.png：左右對照，沒有補償夾爪一直差一點；有補償把命令目標往前挪 ι（有上限）就到位。
字型比照右側流程圖（標楷體＋STIX 數學）。
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle, FancyArrowPatch

FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"
PURPLE, INK, SUB, GRAY = "#5b3a9b", "#1f1530", "#4a3b66", "#8a8494"
PALE, MID = "#ede7f6", "#d1c4e9"
HERE = Path(__file__).resolve().parent


def canvas(w, h):
    fig = plt.figure(figsize=(w, h), dpi=300)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, w)
    ax.set_ylim(0, h)
    ax.axis("off")
    return fig, ax


def arrow(ax, p0, p1, color=INK, lw=1.0, style="-|>", ms=8, ls="-"):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=ms, color=color, lw=lw, linestyle=ls,
                                 shrinkA=0, shrinkB=0))


def delay_timeline():
    """一條時間帶分三段：已執行｜已送出還沒生效｜QP 規劃的新命令；弧形箭頭＝先把中間那段走完。"""
    W, H = 6.4, 1.18
    fig, ax = canvas(W, H)
    xa, xk, xe, xb = 0.08, 0.98, 3.68, 6.32
    yb, hb = 0.40, 0.30
    segs = ((xa, xk, "#dcd8e2", GRAY, "已執行"),
            (xk, xe, MID, PURPLE, "已送出、還沒生效（0.08 s）"),
            (xe, xb, PURPLE, "white", "QP 規劃的新命令"))
    for x0, x1, fc, tc, lab in segs:
        ax.add_patch(Rectangle((x0, yb), x1 - x0, hb, fc=fc, ec="white", lw=1.5))
        ax.text((x0 + x1) / 2, yb + hb / 2, lab, ha="center", va="center", fontsize=12.5, color=tc)
    # 兩個時刻
    ax.plot([xk], [yb], "o", ms=7, color=GRAY, zorder=5, clip_on=False)
    ax.plot([xe], [yb], "o", ms=8, color=PURPLE, zorder=5, clip_on=False)
    ax.text(xk, yb - 0.20, "現在：讀回報狀態", ha="center", va="center", fontsize=12.5, color=INK)
    ax.text(xe, yb - 0.20, "新命令生效：預測起點", ha="center", va="center", fontsize=12.5, color=PURPLE)
    # 先把在途命令走完
    ax.add_patch(FancyArrowPatch((xk, yb + hb + 0.04), (xe, yb + hb + 0.04), arrowstyle="-|>",
                                 mutation_scale=10, color=INK, lw=1.1, connectionstyle="arc3,rad=-0.15"))
    ax.text((xk + xe) / 2, H - 0.10, "先把這段命令照著走完", ha="center", va="center", fontsize=12.5, color=INK)
    fig.savefig(HERE / "左_在途命令前推圖解.png", dpi=300, facecolor="white")
    plt.close(fig)


def gripper(ax, tcp, y, color=INK):
    """俯視夾爪：腕＋掌＋上下兩指，指尖之間的點為 TCP。"""
    palm = tcp - 0.24
    ax.plot([palm - 0.42, palm], [y, y], color=color, lw=3.0, solid_capstyle="butt")
    ax.plot([palm, palm], [y - 0.22, y + 0.22], color=color, lw=3.0, solid_capstyle="projecting")
    for s in (-1, 1):
        ax.plot([palm, tcp + 0.05], [y + s * 0.22, y + s * 0.22], color=color, lw=3.0, solid_capstyle="butt")
    ax.plot([tcp], [y], "o", ms=5.5, color=color, zorder=6)


def obj(ax, cx, y):
    ax.add_patch(plt.Circle((cx, y), 0.16, fc="#f3eef8", ec=GRAY, lw=1.0, zorder=2))
    ax.plot([cx], [y], marker="*", ms=12, color="#c0392b", zorder=5)


def tcp_integral():
    """左右對照：沒有補償差一點到不了；有補償把命令目標往前挪 ι（有上限）就到位。"""
    W, H = 6.4, 1.28
    fig, ax = canvas(W, H)
    y = 0.58
    ax.plot([3.18, 3.18], [0.06, H - 0.06], color="#cfcad6", lw=0.9)
    # 左：沒有補償
    ax.text(0.10, H - 0.13, "沒有補償", ha="left", va="center", fontsize=13, color=GRAY)
    cxl, tl = 2.15, 1.80
    obj(ax, cxl, y)
    gripper(ax, tl, y, color=GRAY)
    ax.text(cxl, y + 0.33, "目標", ha="center", va="center", fontsize=12.5, color="#c0392b")
    ax.annotate("", xy=(cxl, y - 0.36), xytext=(tl, y - 0.36),
                arrowprops=dict(arrowstyle="|-|", color=INK, lw=0.9, mutation_scale=3))
    ax.text((tl + cxl) / 2, y - 0.49, "一直差一點", ha="center", va="center", fontsize=12.5, color=INK)
    # 右：有補償
    ax.text(3.32, H - 0.13, "有補償：命令目標往前挪（有上限）", ha="left", va="center", fontsize=13, color=PURPLE)
    cxr = 4.80
    obj(ax, cxr, y)
    gripper(ax, cxr, y, color=INK)
    xc = cxr + 0.62
    ax.plot([xc], [y], marker="D", ms=6.5, color=PURPLE, zorder=6)
    ax.text(xc + 0.12, y, "命令目標", ha="left", va="center", fontsize=12.5, color=PURPLE)
    arrow(ax, (cxr, y - 0.36), (xc, y - 0.36), color=PURPLE, lw=1.1, ms=8)
    for xx in (cxr, xc):
        ax.plot([xx, xx], [y - 0.42, y - 0.30], color=PURPLE, lw=0.9)
    ax.text((cxr + xc) / 2, y - 0.49, r"挪 $\iota$", ha="center", va="center", fontsize=12.5, color=PURPLE)
    ax.text(cxr, y + 0.33, "到位", ha="center", va="center", fontsize=12.5, color=INK)
    fig.savefig(HERE / "左_TCP積分補償圖解.png", dpi=300, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    delay_timeline()
    tcp_integral()
    print(HERE / "左_在途命令前推圖解.png", HERE / "左_TCP積分補償圖解.png")
