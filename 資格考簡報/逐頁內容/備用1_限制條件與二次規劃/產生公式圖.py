#!/usr/bin/env python3
"""公式圖（透明背景、STIX，與第 17、18 頁同風格）。JSON 每項 [tex 或 tex 列表, 輸出檔名(, 行距倍數)]；列表為多行、靠左對齊。"""
import sys, json, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["mathtext.fontset"] = "stix"
plt.rcParams["font.family"] = "STIXGeneral"


def render(tex, out, fs=34, gap=1.55):
    lines = tex if isinstance(tex, list) else [tex]
    fig = plt.figure(figsize=(0.01, 0.01), dpi=300)
    h = fs / 72 * gap                       # 行距（吋）
    for i, t in enumerate(lines):
        fig.text(0, -i * h / 0.01, f"${t}$", fontsize=fs, color="black", va="baseline")
    fig.savefig(out, dpi=300, transparent=True, bbox_inches="tight", pad_inches=0.04)
    plt.close(fig)


if __name__ == "__main__":
    for item in json.load(open(sys.argv[1], encoding="utf-8")):
        render(item[0], item[1], gap=item[2] if len(item) > 2 else 1.55)
