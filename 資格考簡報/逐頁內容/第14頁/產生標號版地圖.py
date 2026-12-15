#!/usr/bin/env python3
"""第 14 頁左圖：論文圖 2.3 住宅環境平面圖加上任務步驟標號 1–6（12/15 Howard：「標出 123456 在圖上，用跟下面一樣配色」）。

底圖直接呼叫論文圖程式（預口試論文/overleaf/figsrc/ch02/draw_simulation_environment_map.py），
輸出改寫到暫存目錄，不動論文圖檔；再在同一張圖上加標號，配色同下方流程圖（產生任務流程圖.py）：
紫色 #5b3a9b 實心圓、白邊、白字。標號位置（平面圖座標 (u, v) = (世界 y, −世界 x)）：
  1 開門並穿越門口：門的臥室側；  5 回程推門通行與關門：門的客廳側；
  2 茶几圓柱移動中抓取：茶几左側；3 開抽屜取筆、4 關閉抽屜：抽屜櫃標籤兩側；
  6 返回臥室起點：臥室起點（場景登錄檔 start：世界 (1.5, −4.5)）。
畫布大小與原圖相同（8.2 × 5.05 in、360 dpi），投影片換圖後位置大小不變。
用法：/usr/bin/python3 產生標號版地圖.py
輸出：左_住宅模擬環境_任務標號.png
"""
from pathlib import Path
import json
import sys
import tempfile

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[2] / "預口試論文/overleaf/figsrc/ch02"
sys.path.insert(0, str(SRC))
import draw_simulation_environment_map as M                         # noqa: E402
from matplotlib.font_manager import FontProperties                   # noqa: E402
from matplotlib.patches import Circle                                 # noqa: E402

PURPLE = "#5b3a9b"
R_BADGE, FS_BADGE = 0.46, 14.0          # 投影片上顯示約與下方流程圖的編號同大


def main():
    captured = {}
    orig_subplots = M.plt.subplots

    def subplots(*a, **k):
        fig, ax = orig_subplots(*a, **k)
        captured["fig"], captured["ax"] = fig, ax
        return fig, ax

    M.plt.subplots = subplots
    M.OUT = Path(tempfile.mkdtemp(prefix="map14_"))                    # 論文圖檔不被覆寫
    M.main()
    fig, ax = captured["fig"], captured["ax"]

    reg = json.loads(M.REG.read_text())
    st = reg["start"]["pose"]
    coffee = next(f for f in reg["furniture"] if f["name"] == "coffee_table")
    cu, cv = coffee["c"][1], -coffee["c"][0]
    spots = {
        1: (-0.80, 0.62),                                             # 門的臥室側
        5: (0.80, -0.50),                                             # 門的客廳側
        2: (cu - coffee["s"][1] / 2 - 0.62, cv),                      # 茶几左側
        3: (9.00, 3.50),                                              # 抽屜櫃標籤左側
        4: (11.60, 3.50),                                             # 抽屜櫃標籤右側
        6: (st["y"], -st["x"]),                                       # 臥室起點
    }
    font = FontProperties(fname=str(M.FONT))
    for k, (u, v) in spots.items():
        ax.add_patch(Circle((u, v), R_BADGE, fc=PURPLE, ec="white", lw=1.6, zorder=20))
        ax.text(u, v - 0.03, str(k), fontproperties=font, fontsize=FS_BADGE, color="white",
                ha="center", va="center", zorder=21)
    out = HERE / "左_住宅模擬環境_任務標號.png"
    fig.savefig(out, dpi=360, facecolor="white")
    print(out, {k: tuple(round(x, 2) for x in p) for k, p in spots.items()})


if __name__ == "__main__":
    main()
