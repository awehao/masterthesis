#!/usr/bin/env python3
"""第 27 頁（新第 26 頁）兩張圖解。

12/16 第一版「不太好懂」→ 第二版（標楷體、時間帶＋弧形箭頭、左右夾爪對照，存於 舊版/）。
12/17 Howard「補償那一頁的圖解很爛，修正」⇒ 第三版：
  左_在途命令前推圖解.png：時間軸＋命令帶（已執行｜在途命令 D_k 步 0.08 s｜QP 新命令），
      上方狀態列：回報狀態 ●（t_k）→ 依在途命令前推 f_p → 預測起點 ◆（t_k^eff）。
  左_TCP積分補償圖解.png：同一條接近方向上下兩列；無補償 TCP 停在目標前（持續誤差 e_p），
      有界積分補償把命令目標移到 p^d+ι（|ι|≤ι̅），TCP 到達 p^d。
依論文 3.7.1 式（f_p、t_k^eff = t_k + D_k Δt_p）與 3.7.2 式（e_p = p^d − p_E、ι 限幅、p^{d,cmd} = p^d + ι）。
字型改 Noto Sans CJK TC（與簡報內文的黑體一致）。12/17 Howard「圖上不要有公式」⇒ 符號全改中文。
"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyArrowPatch, Rectangle, Circle, Polygon

HERE = Path(__file__).resolve().parent
CACHE = Path.home() / ".cache" / "slide_fonts"


def tc_font(ttc, idx_name="Noto Sans CJK TC"):
    """從 Noto CJK 字型集合取出繁中字面（matplotlib 3.6 讀 .ttc 只取第一個字面＝日文）。"""
    from fontTools.ttLib import TTCollection
    CACHE.mkdir(parents=True, exist_ok=True)
    out = CACHE / (Path(ttc).stem + "-TC.otf")
    if not out.exists():
        for f in TTCollection(ttc).fonts:
            if f["name"].getDebugName(1) == idx_name:
                f.save(out)
                break
    font_manager.fontManager.addfont(str(out))
    return font_manager.FontProperties(fname=str(out)).get_name()


plt.rcParams["font.family"] = tc_font("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
plt.rcParams["mathtext.fontset"] = "stix"
PURPLE, INK, GRAY = "#840684", "#202124", "#8B8B8B"
LAV, LAV2, LIGHT = "#E9D5EA", "#F6ECF6", "#EDEDED"
FS = 12


def canvas(w, h):
    fig = plt.figure(figsize=(w, h), dpi=300)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, w)
    ax.set_ylim(0, h)
    ax.axis("off")
    return fig, ax


def arrow(ax, p0, p1, color=INK, lw=1.2, style="-|>", ms=10, ls="-"):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=ms, color=color, lw=lw,
                                 linestyle=ls, shrinkA=0, shrinkB=0))


def delay_timeline():
    w, h = 6.4, 1.18
    fig, ax = canvas(w, h)
    x0, xk, xe, x1 = .30, 1.25, 3.55, 6.15
    yb, hb = .34, .30
    # 命令帶（在途段寫出 D_k 步與 0.08 s）
    for a, b, fc, tc, lab in ((x0, xk, LIGHT, GRAY, "已執行"),
                              (xk, xe, LAV, INK, "在途命令（已送出，0.08 s）"),
                              (xe, x1, PURPLE, "white", "QP 新命令")):
        ax.add_patch(Rectangle((a, yb), b - a, hb, fc=fc, ec="white", lw=1.5))
        ax.text((a + b) / 2, yb + hb / 2, lab, ha="center", va="center", fontsize=FS, color=tc)
    # 時間軸與刻度
    ya = .26
    arrow(ax, (x0, ya), (w - .10, ya), color=GRAY, lw=1.0, ms=8)
    for x in (xk, xe):
        ax.plot([x, x], [ya - .04, 1.00], color=GRAY, lw=.8, ls=(0, (3, 2)))
    ax.text(xk, .10, "現在", ha="center", va="center", fontsize=FS, color=INK)
    ax.text(xe, .10, "新命令生效", ha="center", va="center", fontsize=FS, color=PURPLE)
    # 狀態列：回報狀態 → 前推 → 預測起點
    ys = .86
    ax.add_patch(Circle((xk, ys), .07, fc="white", ec=INK, lw=1.6, zorder=3))
    ax.text(xk - .13, ys, "回報狀態", ha="right", va="center", fontsize=FS, color=INK)
    arrow(ax, (xk + .10, ys), (xe - .12, ys), color=INK, lw=1.4, ms=11)
    ax.text((xk + xe) / 2, ys + .17, "依在途命令前推", ha="center", va="center", fontsize=FS, color=INK)
    d = .095
    ax.add_patch(Polygon([(xe - d, ys), (xe, ys + d), (xe + d, ys), (xe, ys - d)], closed=True,
                         fc=PURPLE, ec=PURPLE, zorder=3))
    ax.text(xe + .16, ys, "預測起點：QP 從這裡開始預測", ha="left", va="center", fontsize=FS, color=PURPLE)
    fig.savefig(HERE / "左_在途命令前推圖解.png", dpi=300, facecolor="white", bbox_inches="tight", pad_inches=.04)
    plt.close(fig)


def gripper(ax, tcp, y, color):
    """側視平行夾爪，開口朝 +x；tcp 為兩指尖連線中點。"""
    x = tcp
    g = .15
    kw = dict(color=color, lw=2.6, solid_capstyle="round")
    ax.plot([x - .78, x - .32], [y, y], **kw)              # 手腕
    ax.plot([x - .32, x - .32], [y - g, y + g], **kw)      # 掌
    ax.plot([x - .32, x + .02], [y + g, y + g], **kw)      # 上指
    ax.plot([x - .32, x + .02], [y - g, y - g], **kw)      # 下指
    ax.add_patch(Circle((x, y), .035, fc=color, ec=color, zorder=4))


def obj(ax, cx, y):
    ax.add_patch(Circle((cx, y), .105, fc="#FFFFFF", ec=GRAY, lw=1.3, zorder=2))


def tcp_integral():
    w, h = 6.4, 1.36
    fig, ax = canvas(w, h)
    xt = 2.25
    y1, y2 = .92, .36
    ax.plot([xt, xt], [.18, 1.17], color=PURPLE, lw=.9, ls=(0, (3, 2)), zorder=1)
    ax.text(xt, 1.27, "原始目標", ha="center", va="center", fontsize=FS, color=PURPLE)
    # 無補償：TCP 停在目標前
    ax.text(.04, y1, "無補償", ha="left", va="center", fontsize=FS, color=GRAY, fontweight="bold")
    obj(ax, xt, y1)
    xs = xt - .56
    gripper(ax, xs, y1, GRAY)
    ax.annotate("", xy=(xt, y1 - .25), xytext=(xs, y1 - .25),
                arrowprops=dict(arrowstyle="<->", color=GRAY, lw=1.0, shrinkA=0, shrinkB=0))
    ax.text((xs + xt) / 2, y1 - .25, "誤差", ha="center", va="center", fontsize=FS - 1.5, color=GRAY,
            bbox=dict(fc="white", ec="none", pad=1.2))
    ax.text(xt + .25, y1, "TCP 停在目標前，留下持續誤差", ha="left", va="center",
            fontsize=FS - .5, color=INK)
    # 有界積分補償：命令目標往前移 ι，TCP 到達原始目標
    ax.text(.04, y2, "有界積分補償", ha="left", va="center", fontsize=FS, color=PURPLE, fontweight="bold")
    obj(ax, xt, y2)
    gripper(ax, xt, y2, INK)
    xc = xt + .42
    dd = .085
    ax.add_patch(Polygon([(xc - dd, y2), (xc, y2 + dd), (xc + dd, y2), (xc, y2 - dd)], closed=True,
                         fc=PURPLE, ec=PURPLE, zorder=3))
    ax.annotate("", xy=(xc, y2 - .24), xytext=(xt, y2 - .24),
                arrowprops=dict(arrowstyle="-|>", color=PURPLE, lw=1.1, shrinkA=0, shrinkB=0, mutation_scale=9))
    ax.text(xc + .25, y2 + .11, "命令目標往前移（修正量有上限）", ha="left",
            va="center", fontsize=FS - .5, color=PURPLE)
    ax.text(xc + .25, y2 - .16, "TCP 到達原始目標，完成仍以原始目標判定", ha="left", va="center",
            fontsize=FS - 1, color=INK)
    fig.savefig(HERE / "左_TCP積分補償圖解.png", dpi=300, facecolor="white", bbox_inches="tight", pad_inches=.04)
    plt.close(fig)


if __name__ == "__main__":
    delay_timeline()
    tcp_integral()
    print("左_在途命令前推圖解.png", "左_TCP積分補償圖解.png")
