#!/usr/bin/env python3
"""備用頁 2：Mask R-CNN ResNet-50-FPN v2 推論架構（中文標注、橫式版面，供投影片使用）。
結構與數值同論文圖 3.6（figsrc/ch03/build_condensed_figures.py 的 mask_architecture），
已對照 evaluation/house_seg.py：torchvision maskrcnn_resnet50_fpn_v2、COCO 初始權重、
min_size 480／max_size 640、分類外框與遮罩預測層換成 7 類（六類目標＋背景）。
12/06 晚 Howard：「給我有中文標注的圖」。拉丁字用 STIX，中文退回標楷體。"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle

HERE = Path(__file__).resolve().parent
KAIU = "/home/howardchen/masterthesis/預口試論文/overleaf/fonts/kaiu.ttf"
font_manager.fontManager.addfont(KAIU)
plt.rcParams.update({"font.family": ["STIXGeneral", font_manager.FontProperties(fname=KAIU).get_name()],
                     "savefig.facecolor": "white"})
INK, ACC, PALE, FEAT = "#1f1530", "#840684", "#f7ecf6", "#ece9f0"
FS = 13
BOXES = []

W, H = 12.25, 5.0
fig = plt.figure(figsize=(W, H), dpi=300)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")


def txt(x, y, s, size=FS, **kw):
    o = dict(ha="center", va="center", fontsize=size, color=INK, linespacing=1.25, zorder=20)
    o.update(kw)
    return ax.text(x, y, s, **o)


def box(x, y, w, h, s, fill="white", ec=INK, lw=1.0, size=FS):
    r = Rectangle((x - w / 2, y - h / 2), w, h, fc=fill, ec=ec, lw=lw, zorder=5)
    ax.add_patch(r)
    BOXES.append((r, txt(x, y, s, size)))


def arrow(a, b):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=11, lw=1.0, color=INK,
                                 shrinkA=0, shrinkB=0, zorder=8))


def line(pts):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=INK, lw=1.0, zorder=7)


def plus(x, y, r=.12):
    ax.add_patch(Circle((x, y), r, fc="white", ec=INK, lw=1.0, zorder=10))
    txt(x, y - .01, "+", FS)


# ---------------- (a) 骨幹網路與特徵金字塔
txt(.05, 4.86, "(a) 骨幹網路（ResNet-50）與特徵金字塔（FPN）", FS + 1, ha="left")
yc, hc = 4.30, .72
box(.80, yc, 1.45, hc, "RGB 影像\n3×480×640")
box(2.45, yc, 1.45, hc, "前端卷積\n7×7、池化")
arrow((1.525, yc), (1.725, yc))
cx = [4.35, 6.05, 7.75, 9.45]
cw = 1.45
for i, (x, n, ch) in enumerate(zip(cx, [3, 4, 6, 3], [256, 512, 1024, 2048])):
    box(x, yc, cw, hc, f"C{i + 2}：{n} 個區塊\n{ch} 通道")
    arrow(((cx[i - 1] if i else 2.45) + .725, yc), (x - .725, yc))
yp, yq = 3.05, 3.62                      # P 列中心、相加圓圈中心
for i, x in enumerate(cx):
    arrow((x, yc - hc / 2), (x, yq + .12))
    plus(x, yq)
    arrow((x, yq - .12), (x, yp + .21))
    box(x, yp, cw, .42, f"P{i + 2}：256 通道", fill=FEAT)
    if i < 3:
        arrow((cx[i + 1] - .12, yq), (x + .12, yq))
box(11.35, yp, 1.55, .42, "P6：P5 池化", fill=FEAT)
arrow((cx[3] + .725, yp), (11.35 - .775, yp))
txt(.10, 3.76, "殘差區塊：1×1、3×3、1×1 卷積＋跳接", FS - 1, ha="left")     # 說明上方 C2–C5
for y, sym, s_ in [(3.36, "↓", "側向 1×1 卷積"), (3.10, "←", "上採樣 2 倍後相加"), (2.84, "", "相加後經 3×3 卷積得 P2–P5")]:
    txt(.22, y, sym, FS - 1)                                                 # 箭頭符號固定欄位，文字對齊
    txt(.45, y, s_, FS - 1, ha="left")

# ---------------- (b)(c)(d) 共用欄位
cols = [(2.30, 1.30), (4.175, 1.85), (6.475, 2.15), (8.85, 2.00), (11.175, 2.05)]
hr = .66
yb, ycc, yd = 2.28, 1.32, .36
rows = [(yb, "(b) 區域候選網路", ["P2–P6 特徵", "RPN\n2 層 3×3 卷積", "1×1 卷積\n物件分數、外框", "非極大值抑制\n候選框"]),
        (ycc, "(c) 分類與外框", ["P2–P5 特徵", "RoIAlign\n256×7×7", "4 層卷積\n全連接 1024", "類別分數：7\n外框修正：7×4"]),
        (yd, "(d) 遮罩分支", ["P2–P5 特徵", "RoIAlign\n256×14×14", "4 層卷積\n2×2 反卷積", "1×1 卷積\n7×28×28",
                              "取該類遮罩、sigmoid\n縮放回原圖、二值化"])]
for y, lab, items in rows:
    txt(.05, y, lab, FS + 1, ha="left")
    for k, s in enumerate(items):
        x, w = cols[k]
        last = (y == yd and k == 4)
        box(x, y, w, hr, s, fill=FEAT if k == 0 else (PALE if last else "white"),
            ec=ACC if last else INK, lw=1.4 if last else 1.0)
        if k:
            px, pw = cols[k - 1]
            arrow((px + pw / 2, y), (x - w / 2, y))
# 候選框 → (c) RoIAlign；偵測框 → (d) RoIAlign
for (y0, y1, label) in [(yb, ycc, "候選框"), (ycc, yd, "偵測框")]:
    ym = (y0 + y1) / 2
    line([(cols[3][0], y0 - hr / 2), (cols[3][0], ym), (cols[1][0], ym)])
    arrow((cols[1][0], ym), (cols[1][0], y1 + hr / 2))
    txt((cols[1][0] + cols[3][0]) / 2, ym, label, FS - 1, bbox=dict(fc="white", ec="none", pad=1.5))

# ---------------- 版面檢查：文字不得超出方框或畫布
fig.canvas.draw()
rd = fig.canvas.get_renderer()
fw, fh = fig.canvas.get_width_height()
bad = []
for r, t in BOXES:
    rb, tb = r.get_window_extent(rd), t.get_window_extent(rd)
    if not (rb.x0 + 4 < tb.x0 and tb.x1 < rb.x1 - 4 and rb.y0 + 2 < tb.y0 and tb.y1 < rb.y1 - 2):
        bad.append(t.get_text())
for t in ax.texts:
    b = t.get_window_extent(rd)
    if b.x0 < 0 or b.y0 < 0 or b.x1 > fw or b.y1 > fh:
        bad.append("超出畫布：" + t.get_text())
if bad:
    raise SystemExit("版面問題：" + "｜".join(bad))
out = HERE / "中_MaskRCNN推論架構.png"
fig.savefig(out, dpi=300)
print(out)
