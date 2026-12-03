#!/usr/bin/env python3
"""臺灣 65 歲以上人口占比里程碑（第 4 頁研究背景用）。

資料：內政部戶籍統計
- 1993 年：7%（高齡化社會門檻）
- 2018 年 3 月底：14.05%（高齡社會）
- 2025 年 12 月底：20.06%（超高齡社會；經濟日報 2026-01-09 報導內政部統計）
只畫三個官方里程碑，不在點之間連線，避免暗示中間年份的數值。
"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

OUT = Path(__file__).with_name("assets") / "taiwan_aging_milestones.png"
ACCENT = "#840684"   # 簡報章節導覽列紫色
INK = "#222222"
MUTED = "#6b6b6b"
GRID = "#e4e4e4"

def load_tc_fonts():
    """從系統 Noto CJK 的 .ttc 取出繁中（TC）字面；matplotlib 只會讀 .ttc 第一個字面（JP）。"""
    import tempfile
    from fontTools.ttLib import TTCollection
    cache = Path(tempfile.gettempdir()) / "noto_tc_fonts"
    cache.mkdir(exist_ok=True)
    for w in ("Regular", "Bold"):
        dst = cache / f"NotoSansCJKtc-{w}.otf"
        if not dst.exists():
            for face in TTCollection(f"/usr/share/fonts/opentype/noto/NotoSansCJK-{w}.ttc").fonts:
                if face["name"].getDebugName(1) == "Noto Sans CJK TC":
                    face.save(dst)
                    break
        font_manager.fontManager.addfont(str(dst))

load_tc_fonts()
plt.rcParams["font.family"] = "Noto Sans CJK TC"

pts = [
    (1993.0, 7.0, "1993", "高齡化社會", "7%"),
    (2018.25, 14.05, "2018.03", "高齡社會", "14.05%"),
    (2025.95, 20.06, "2025.12", "超高齡社會", "20.06%"),
]

fig, ax = plt.subplots(figsize=(7.2, 4.3), dpi=250)
ax.set_xlim(1988, 2030)
ax.set_ylim(0, 26)

for y in (7, 14, 20):
    ax.axhline(y, color=GRID, lw=1, zorder=0, ls=(0, (4, 3)))
    ax.text(2030.2, y, f"{y}%", va="center", ha="left", fontsize=9, color=MUTED)

for x, y, yr, stage, val in pts:
    ax.plot([x, x], [0, y], color=ACCENT, lw=2.2, solid_capstyle="butt", zorder=2)
    ax.scatter([x], [y], s=70, color=ACCENT, edgecolor="white", linewidth=2, zorder=3)
    ax.text(x, y + 1.3, val, ha="center", va="bottom", fontsize=13,
            color=INK, fontweight="bold")
    ax.text(x, y + 3.6, stage, ha="center", va="bottom", fontsize=10.5, color=INK)
    ax.text(x, -1.2, yr, ha="center", va="top", fontsize=10, color=INK)

# 間隔標註：1993→2018 約 25 年，2018→2025 約 8 年
def span(x0, x1, label, yb=-4.6):
    ax.annotate("", xy=(x0, yb), xytext=(x1, yb),
                arrowprops=dict(arrowstyle="<->", color=MUTED, lw=1),
                annotation_clip=False)
    ax.text((x0 + x1) / 2, yb - 0.6, label, ha="center", va="top",
            fontsize=10, color=MUTED)

span(1993.0, 2018.25, "約 25 年")
span(2018.25, 2025.95, "約 8 年")

ax.set_yticks([])
ax.set_xticks([])
for s in ("top", "right", "left"):
    ax.spines[s].set_visible(False)
ax.spines["bottom"].set_color("#9a9a9a")
ax.text(1988, 25.5, "65 歲以上人口占比", fontsize=10, color=MUTED, va="top")

fig.subplots_adjust(left=0.03, right=0.92, top=0.97, bottom=0.24)
OUT.parent.mkdir(exist_ok=True)
fig.savefig(OUT, facecolor="white")
print(OUT)
