#!/usr/bin/env python3
"""依舊版「資格考試_完整講稿」版面產生逐頁講稿 HTML（A4 直式，每頁：頁首、標題、投影片圖、口試講稿、頁尾）。"""
import html
import re
import sys
from pathlib import Path

B = Path(__file__).resolve().parent
script = Path(sys.argv[1]).read_text(encoding="utf-8")
out = Path(sys.argv[2])

TITLES = ["封面", "目錄", "研究背景", "研究背景", "研究動機：住宅動態環境中的導航與操作整合",
          "研究動機：命令執行差異對預測控制的影響", "文獻回顧：幾何預測控制、避障與全身控制",
          "文獻回顧：關節式物件操作與執行動態", "研究目標", "研究系統", "移動式機械手臂", "感測配置與坐標系",
          "導航架構", "模擬環境與住宅任務", "整體控制架構", "研究方法", "底盤幾何誤差模型", "全身運動學與增廣模型",
          "手臂設定點追蹤模型", "目標函數", "障礙感知與運動估測", "候選運動評估與參考更新", "CBF 避障與原始雷射防護",
          "視覺目標估測", "底盤選位和移動中接近", "門與抽屜機構操作", "執行補償與控制流程", "實驗成果",
          "實驗設定與手臂模型驗證", "動態導航比較與消融實驗", "操作策略比較", "住宅整合任務", "代表案例",
          "計算效能、失敗案例及限制", "小結與未來工作", "小結", "未來工作", "Thank You"]
N = len(TITLES)

pages = {}
for blk in re.split(r"^## ", script, flags=re.M)[1:]:
    num, body = blk.split("\n", 1)
    pages[int(num)] = [p.strip() for p in body.strip().split("\n\n") if p.strip()]
assert sorted(pages) == list(range(1, N + 1)), sorted(pages)

CSS = """
@page { size: A4; margin: 0; }
* { box-sizing: border-box; }
html, body { margin: 0; padding: 0; }
body { font-family: "Noto Sans CJK TC", "Noto Sans TC", sans-serif; color: #222; }
.page { position: relative; width: 210mm; height: 297mm; overflow: hidden; page-break-after: always; }
.page:last-child { page-break-after: auto; }
.bar { position: absolute; left: 0; top: 0; width: 210mm; height: 1.8mm; background: #750E7A; }
.hdr { position: absolute; left: 12.7mm; top: 5.9mm; font-size: 8.6pt; color: #666; letter-spacing: .02em; }
.ttl { position: absolute; left: 12.7mm; top: 12.4mm; font-size: 15pt; font-weight: 700; color: #750E7A; }
.ttl .n { margin-right: .45em; }
.frame { position: absolute; left: 12.7mm; top: 21.8mm; width: 184.6mm; height: 103.9mm; border: .25mm solid #c9c9c9; }
.frame img { display: block; width: 100%; height: 100%; }
.body { position: absolute; left: 12.7mm; top: 129.6mm; width: 184.6mm; }
.lab { font-size: 12pt; font-weight: 700; color: #750E7A; padding-bottom: 1.2mm; border-bottom: .25mm solid #d9d9d9; margin-bottom: 2.6mm; }
p { margin: 0 0 2.4mm 0; font-size: 12pt; line-height: 1.56; text-align: left; word-break: break-all; }
.note { background: #F2ECF5; color: #666; font-size: 10.6pt; line-height: 1.6; padding: 1.8mm 3mm; margin: 0 0 2.4mm 0; }
.ftr { position: absolute; left: 12.7mm; top: 286.6mm; width: 184.6mm; border-top: .25mm solid #d9d9d9; padding-top: 2.4mm;
       font-size: 8.6pt; color: #666; display: flex; justify-content: space-between; }
"""

parts = ['<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8">'
         '<title>碩士班研究生資格考試｜逐頁完整講稿</title><style>' + CSS + '</style></head><body>']
for i in range(1, N + 1):
    paras = []
    for p in pages[i]:
        m = re.match(r"^\[(提示|核對)\]\s*(.*)$", p, flags=re.S)
        if m:
            paras.append(f'<div class="note">[{m.group(1)}] {html.escape(m.group(2))}</div>')
        else:
            paras.append(f"<p>{html.escape(p)}</p>")
    img = (B / "slides" / f"s-{i:02d}.png").as_uri()
    parts.append(f'''<div class="page"><div class="bar"></div>
<div class="hdr">碩士班研究生資格考試 / 逐頁講稿</div>
<div class="ttl"><span class="n">{i:02d}</span>{html.escape(TITLES[i - 1])}</div>
<div class="frame"><img src="{img}"></div>
<div class="body"><div class="lab">口試講稿</div>{''.join(paras)}</div>
<div class="ftr"><span>陳文顥 / 2026.12.21</span><span>{i:02d} / {N}</span></div></div>''')
parts.append("</body></html>")
out.write_text("\n".join(parts), encoding="utf-8")
print(out, N)
