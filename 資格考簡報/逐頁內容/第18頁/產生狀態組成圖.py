# 第 18 頁：增廣預測狀態（15 維）與控制輸入（9 維）組成示意；寬度與維度成正比，標楷體＋STIX 公式，紫色系
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle

HERE = Path(__file__).resolve().parent
FONT = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(FONT)
plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT).get_name()
plt.rcParams["mathtext.fontset"] = "stix"

PURPLE, INK, SUB = "#5b3a9b", "#1f1530", "#4a3b66"
BASE, ARM, SET = "#ede7f6", "#d1c4e9", "#b39ddb"   # 底盤、實際關節、設定點

W, H = 5.5, 2.55
fig = plt.figure(figsize=(W, H), dpi=300)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")

x0, bh = 0.06, 0.74
unit = (W - 2 * x0) / 15                   # 寬度與維度成正比

def row(y, title, blocks):
    ax.text(x0, y + bh + 0.22, title, ha="left", va="center", fontsize=15, color=INK)
    x = x0
    for dim, fc, math, name in blocks:
        w = dim * unit
        ax.add_patch(Rectangle((x, y), w, bh, fc=fc, ec=PURPLE, lw=1.3))
        ax.text(x + w / 2, y + bh * 0.68, math, ha="center", va="center", fontsize=15, color=INK)
        ax.text(x + w / 2, y + bh * 0.25, name, ha="center", va="center", fontsize=11.5, color=SUB)
        x += w

row(1.43, r"預測狀態　$\zeta_k\in\mathbb{R}^{15}$",
    [(3, BASE, r"$e_B\in\mathbb{R}^{3}$", "底盤誤差"), (6, ARM, r"$q_a\in\mathbb{R}^{6}$", "實際關節位置"),
     (6, SET, r"$s_a\in\mathbb{R}^{6}$", "關節設定點")])
row(0.10, r"控制輸入　$u_k\in\mathbb{R}^{9}$",
    [(3, BASE, r"$\delta\xi\in\mathbb{R}^{3}$", "底盤速度偏差"), (6, SET, r"$u_a\in\mathbb{R}^{6}$", "設定點變化率")])

out = HERE / "右_增廣狀態組成.png"
fig.savefig(out, dpi=300, facecolor="white")
print(out)
