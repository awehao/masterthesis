#!/usr/bin/env python3
"""2025 年服務型機器人銷量與年增率（第 4 頁研究背景，左圖）。

資料只取論文文獻 [2]（IFR, "Global sales of professional service robots surge 24%", 2026-09-30）原句：
- "Overall sales of consumer robots increased by 37% to almost 34.2 million units in 2025."
- "Consumer service robots have primarily consisted of domestic robots aimed at the mass market."
- "Global shipments of professional service robots increased by 24% to almost 250,000 units in 2025"
兩者差約 137 倍，長條圖無法閱讀，改用數字卡。
"""
from pathlib import Path
import tempfile
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch

OUT = Path(__file__).with_name("assets") / "service_robot_sales_2025.png"
ACCENT = "#840684"   # 簡報章節導覽列紫色
INK = "#222222"
MUTED = "#6b6b6b"
LINE = "#d6d6d6"


def load_tc_fonts():
    """從系統 Noto CJK 的 .ttc 取出繁中（TC）字面；matplotlib 只會讀 .ttc 第一個字面（JP）。"""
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

fig = plt.figure(figsize=(7.2, 4.05), dpi=250)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 72)
ax.set_ylim(0, 40.5)
ax.axis("off")

cards = [
    # x0, 標題, 數字, 單位, 年增, 補充, 強調
    (2.0, "消費型服務機器人", "3,420", "萬臺", "年增 37%", "以家務機器人為主", True),
    (37.0, "專業服務型機器人", "25", "萬臺", "年增 24%", "", False),
]
W, H, Y0 = 33.0, 34.0, 3.5
for x0, title, num, unit, growth, extra, hot in cards:
    ax.add_patch(FancyBboxPatch((x0, Y0), W, H, boxstyle="round,pad=0,rounding_size=1.2",
                                facecolor="white", edgecolor=LINE, linewidth=1.2))
    ax.add_patch(FancyBboxPatch((x0, Y0 + H - 1.6), W, 1.6, boxstyle="square,pad=0",
                                facecolor=ACCENT if hot else "#b5b5b5", edgecolor="none"))
    ax.text(x0 + 2.2, Y0 + H - 5.2, title, fontsize=15, color=INK, va="top")
    ax.text(x0 + 2.0, Y0 + 17.0, num, fontsize=46, color=INK, fontweight="bold",
            va="baseline", ha="left")
    # 單位接在數字後
    t = ax.texts[-1]
    fig.canvas.draw()
    bb = t.get_window_extent().transformed(ax.transData.inverted())
    ax.text(bb.x1 + 0.8, Y0 + 17.0, unit, fontsize=18, color=INK, va="baseline")
    ax.text(x0 + 2.2, Y0 + 10.5, growth, fontsize=17,
            color=ACCENT if hot else MUTED, fontweight="bold", va="baseline")
    if extra:
        ax.text(x0 + 2.2, Y0 + 4.2, extra, fontsize=13, color=MUTED, va="baseline")
    ax.text(x0 + W - 2.0, Y0 + 4.2, "2025 年銷量", fontsize=11, color=MUTED,
            va="baseline", ha="right")

OUT.parent.mkdir(exist_ok=True)
fig.savefig(OUT, facecolor="white")
print(OUT)
