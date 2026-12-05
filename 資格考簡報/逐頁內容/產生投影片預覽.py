#!/usr/bin/env python3
"""逐頁內容 → 單頁投影片預覽（學姐模板：導覽列、紫色左上標題、N/38 頁碼）。

用法：python3 產生投影片預覽.py 15
輸出：第NN頁/預覽_第NN頁.pptx 與 預覽_第NN頁.png（LibreOffice 轉檔）。
沿用 資格考簡報/build_qualification.py 的模板框架；【】內文字改藍色。
"""
from pathlib import Path
import importlib.util
import re
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
TOTAL = 38

spec = importlib.util.spec_from_file_location("tsai_format", ROOT / "預口試簡報/build_40_tsai_format.py")
f = importlib.util.module_from_spec(spec)
spec.loader.exec_module(f)
d = f.d
NS = d.NS
BLUE, INK = "4472C4", "202124"


def rich(s, x, y, w, h, text, size=16, align="l", spacing=135):
    """文字框；【xx】轉成藍色粗體 run，其餘黑色。"""
    sp = s.text(x, y, w, h, " ", size, INK, False, align, spacing=spacing)
    body = sp.find("p:txBody", NS)
    for p in body.findall("a:p", NS):
        body.remove(p)
    for line in text.split("\n"):
        p = d.el("a:p", body)
        pp = d.el("a:pPr", p, algn=align)
        d.el("a:spcPct", d.el("a:lnSpc", pp), val=round(spacing * 1000))
        d.el("a:spcPts", d.el("a:spcAft", pp), val="0")
        for part in re.split(r"(【[^】]*】)", line):
            if not part:
                continue
            blue = part.startswith("【")
            run = d.el("a:r", p)
            rp = d.el("a:rPr", run, lang="zh-TW", altLang="en-US", sz=round(size * 100), b=int(blue))
            d.fill(rp, BLUE if blue else INK)
            for tag in ("a:latin", "a:ea", "a:cs"):
                d.el(tag, rp, typeface=d.FONT)
            d.el("a:t", run).text = part.strip("【】") if blue else part
        d.el("a:endParaRPr", p, lang="zh-TW", sz=round(size * 100))
    return sp


def caption(s, x, y, w, text, size=12):
    s.text(x, y, w, .30, text, size, INK, False, "ctr", spacing=105)


def frame(title, section, number):
    s = d.Slide(title, section, 1, "", "", 50)
    f.clear_body(s)
    s.number = number
    f.navigation(s)
    f.title_shape(s, title)
    f.footer(s)
    for sp in s.tree.findall("p:sp", NS):
        tx = f.content(sp)
        r = f.rect_of(sp)
        if r and abs(r[1]) < .01:
            if tx == "實驗場域":
                f.replace_text(sp, "研究系統")
            if tx == "小結與未來工作":
                f.replace_text(sp, "結論與未來工作")
        if tx == "/40":
            f.replace_text(sp, f"/{TOTAL}", 12, color="8B8B8B", bold=False)
    return s


# ---------------------------------------------------------------- 各頁版面
def page15():
    dirp = HERE / "第15頁"
    s = frame("整體控制架構", 1, 15)
    img = dirp / "中_整體控制架構.png"
    h = 4.66
    w = h * 2160 / 1118
    s.picture(img, (d.W - w) / 2, 1.40, w, h)
    caption(s, .65, 1.40 + h + .05, 12.0, "導航、視覺與操作之整體控制架構設計")
    para = ("　　感知與參考生成模組提供障礙資訊、操作目標與導航參考，【全身預測控制器】在同一個最佳化問題中"
            "共同求解底盤與手臂輸入；命令經處理後送至執行端，實際命令與狀態再回授至下一輪控制，"
            "使導航、接近、抓取與機構操作能連續銜接。")
    rich(s, .65, 6.42, 12.0, .62, para, 15)
    return s, dirp


PAGES = {15: page15}


def main(n):
    d.SLIDES.clear()
    s, dirp = PAGES[n]()
    tmp = Path(tempfile.mkdtemp(prefix="slidepv_", dir="/tmp/claude-1000/-home-howardchen-masterthesis/3d0b63d8-aeaf-4390-9d17-4038b659e230/scratchpad"))
    d.OUT = tmp
    d.TOTAL_SLIDES = 1
    d.DEST = tmp / f"預覽_第{n}頁.pptx"
    real_number = s.number
    s.number = 1                      # 單頁檔案內部編號；頁碼文字已寫成 n/38
    d.write_deck()
    s.number = real_number
    subprocess.run(["soffice", "--headless", "--convert-to", "pdf", "--outdir", str(tmp), str(d.DEST)],
                   check=True, capture_output=True, timeout=180)
    pdf = d.DEST.with_suffix(".pdf")
    subprocess.run(["pdftoppm", "-r", "150", "-png", "-singlefile", str(pdf), str(tmp / "pv")], check=True)
    shutil.copy(d.DEST, dirp / d.DEST.name)
    shutil.copy(tmp / "pv.png", dirp / f"預覽_第{n}頁.png")
    shutil.rmtree(tmp)
    print(dirp / f"預覽_第{n}頁.png")


if __name__ == "__main__":
    main(int(sys.argv[1]))
