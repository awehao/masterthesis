# 第 14 頁：住宅任務流程圖（橫向一直線，六步驟，紫／淺紫配色），字型同論文圖（標楷體 kaiu.ttf）
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Circle

HERE = Path(__file__).resolve().parent
FONT = Path("/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf")
font_manager.fontManager.addfont(str(FONT))
fp = font_manager.FontProperties(fname=str(FONT))
plt.rcParams["font.family"] = fp.get_name()

STEPS = [
    ("開門並穿越門口", "臥室 → 客廳"),
    ("茶几圓柱移動中抓取", "客廳｜車尾收納"),
    ("開抽屜取筆", "右側房間｜車尾收納"),
    ("關閉抽屜", "右側房間"),
    ("回程推門通行與關門", "客廳 → 臥室"),
    ("返回臥室起點", "臥室"),
]

W, H = 12.4, 1.35          # 英吋
fig = plt.figure(figsize=(W, H), dpi=300)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")

margin, gap = 0.20, 0.30
bw = (W - 2 * margin - 5 * gap) / 6
bh, y0 = 0.95, 0.14
INK, SUB = "#1f1530", "#4a3b66"
PURPLE, LAVENDER = "#5b3a9b", "#ede7f6"   # 框線／編號／箭頭用紫色，框內填淺紫

for i, (title, sub) in enumerate(STEPS):
    x0 = margin + i * (bw + gap)
    ax.add_patch(FancyBboxPatch((x0, y0), bw, bh, boxstyle="round,pad=0,rounding_size=0.06",
                                fc=LAVENDER, ec=PURPLE, lw=1.5))
    cx = x0 + bw / 2
    ax.text(cx, y0 + bh * 0.60, title, ha="center", va="center", fontsize=12, color=INK)
    ax.text(cx, y0 + bh * 0.26, sub, ha="center", va="center", fontsize=10.5, color=SUB)
    # 步驟編號（左上角黑底圓）
    ax.add_patch(Circle((x0 + 0.02, y0 + bh - 0.02), 0.14, fc=PURPLE, ec="white", lw=1.2, zorder=3))
    ax.text(x0 + 0.02, y0 + bh - 0.025, str(i + 1), ha="center", va="center",
            fontsize=10.5, color="white", zorder=4)
    if i < 5:
        ax.annotate("", xy=(x0 + bw + gap - 0.03, y0 + bh / 2), xytext=(x0 + bw + 0.03, y0 + bh / 2),
                    arrowprops=dict(arrowstyle="-|>", lw=1.5, color=PURPLE, mutation_scale=13))

out = HERE / "下_任務流程圖.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out)
