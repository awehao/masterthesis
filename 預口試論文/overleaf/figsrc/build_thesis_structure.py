"""Thesis structure diagram for Section 1.4 (chapter relations). No data; layout only."""
from pathlib import Path
import os
import tempfile

os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "thesis_structure_mpl"))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import FancyArrowPatch, Rectangle

HERE = Path(__file__).resolve().parent
FONT = FontProperties(fname=str(HERE.parent / "fonts/kaiu.ttf"))
INK, LIGHT = "#161616", "#eeeeee"


def box(ax, x, y, w, h, title, body):
    ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, ec=INK, fc="white", lw=.9, zorder=3))
    ax.add_patch(Rectangle((x - w / 2, y + h / 2 - .42), w, .42, ec=INK, fc=LIGHT, lw=.9, zorder=4))
    ax.text(x, y + h / 2 - .21, title, ha="center", va="center", fontproperties=FONT, fontsize=12.5, color=INK, zorder=5)
    if body:
        ax.text(x, y - .21, body, ha="center", va="center", fontproperties=FONT, fontsize=10.5,
                color=INK, linespacing=1.35, zorder=5)


def arrow(ax, a, b):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=10, lw=.9, color=INK,
                                 shrinkA=0, shrinkB=0, zorder=2))


fig = plt.figure(figsize=(6.6, 4.1))
ax = fig.add_axes([0, 0, 1, 1])
ax.set(xlim=(0, 10), ylim=(0, 6.2))
ax.axis("off")
box(ax, 5.0, 5.55, 8.8, 1.0, "第一章　緒論", "研究背景、動機與目的、文獻回顧與研究缺口")
box(ax, 2.7, 3.75, 4.4, 1.55, "第二章　研究系統介紹", "平台規格、感測與命令介面\n模擬環境、問題定義與任務流程")
box(ax, 7.3, 3.75, 4.4, 1.55, "第三章　研究方法", "增廣預測模型、全身最佳化\n動態避障、視覺參考與機構約束")
box(ax, 5.0, 1.95, 8.8, 1.0, "第四章　實驗方法與結果分析", "模型驗證、導航比較、操作策略比較與住宅整合任務")
box(ax, 5.0, 0.55, 8.8, 1.0, "第五章　結論與未來工作", "研究成果與貢獻、未來研究方向")
arrow(ax, (2.7, 5.05), (2.7, 4.525))
arrow(ax, (7.3, 5.05), (7.3, 4.525))
arrow(ax, (4.9, 3.75), (5.1, 3.75))
arrow(ax, (2.7, 2.975), (2.7, 2.45))
arrow(ax, (7.3, 2.975), (7.3, 2.45))
arrow(ax, (5.0, 1.45), (5.0, 1.05))
out = HERE / "ch01"
out.mkdir(exist_ok=True)
for ext in ("png", "pdf"):
    fig.savefig(out / f"thesis_structure.{ext}", dpi=260, bbox_inches="tight", pad_inches=.06, facecolor="white")
print(out / "thesis_structure.png")
