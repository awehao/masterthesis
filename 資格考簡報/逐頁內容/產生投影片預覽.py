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
TOTAL = 39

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


def divider(native, cn, en, number, section):
    """章節分隔頁：直接沿用學姐模板原分隔頁物件（紫色色帶、中英文標題、章節編號）。"""
    s = d.Slide(cn, section, 2, "", "", 8)
    f.section(s, native)
    olds = {3: ("研究背景", "Research Background"), 10: ("實驗場域", "Experimental Environment"),
            15: ("研究方法", "Research Methodology"), 24: ("實驗成果", "Experimental Results"),
            33: ("小結與未來工作", "Conclusions and Future Works")}[native]
    if olds[0] != cn:
        f.replace_text(f.find_text(s.root, olds[0]), cn)
    if olds[1] != en:
        f.replace_text(f.find_text(s.root, olds[1]), en)
    s.title = cn
    s.cs.set("name", cn)
    s.number = number
    return s


def page16():
    return divider(15, "研究方法", "Research Methodology", 16, 2), HERE / "第16頁"


def formula(s, path, x, y, pt=22, src_pt=34, dpi=300):
    """公式圖以 src_pt 字級、dpi 解析度產生；依 pt 等比縮放，所有公式字級一致。"""
    from PIL import Image
    wpx, hpx = Image.open(path).size
    k = pt / src_pt / dpi
    s.picture(path, x, y, wpx * k, hpx * k)
    return hpx * k


def page17():
    dirp = HERE / "第17頁"
    s = frame("底盤幾何誤差模型", 2, 17)
    lx, lw = .60, 6.95
    rich(s, lx, 1.42, lw, .72,
         "　　全向底盤的位姿以平面剛體運動群【SE(2)】表示，包含平面位置與偏航角；本體速度包含縱向、橫向速度與偏航角速度。", 16)
    items = [("本體速度與位姿運動", "式1_本體速度.png"),
             ("幾何追蹤誤差與速度偏差", "式2_幾何追蹤誤差.png"),
             ("小誤差下的離散誤差模型", "式3_離散誤差模型.png")]
    y = 2.28
    for head, png in items:
        s.text(lx, y, lw, .36, head, 16, INK, True, "l", spacing=110)
        fh = formula(s, dirp / png, lx + .15, y + .40)
        y += .40 + fh + .30
    rw = 5.40
    rh = rw * 819 / 2320
    rx = 7.70
    s.picture(dirp / "右_旋轉與角度主值.png", rx, 2.45, rw, rh)
    caption(s, rx, 2.45 + rh + .08, rw, "旋轉與角度主值表示之比較")
    rich(s, .65, 5.90, 12.0, .70,
         "　　追蹤誤差由參考位姿與目前位姿的【相對變換】取對數得到，而不是直接相減偏航角，因此偏航角跨越 ±π 時誤差仍保持連續。"
         "離散模型為小誤差下的局部近似，控制器每次更新都由目前位姿重新計算誤差。", 16)
    return s, dirp


def page18():
    dirp = HERE / "第18頁"
    s = frame("全身運動學與增廣模型", 2, 18)
    lx, lw = .60, 6.30
    rich(s, lx, 1.42, lw, .72,
         "　　底盤平面位姿與六軸關節組成【九維全身構型】，末端位姿由底盤位姿、手臂安裝變換與手臂正向運動學串接而得。", 16)
    y = 2.30
    for head, png in [("九維全身構型", "式1_全身構型.png"), ("末端正向運動學", "式2_正向運動學.png"),
                      ("末端速度", "式3_末端速度.png")]:
        s.text(lx, y, lw, .36, head, 16, INK, True, "l", spacing=110)
        fh = formula(s, dirp / png, lx + .15, y + .40)
        y += .40 + fh + .32
    rx, rw = 7.25, 5.55
    rich(s, rx, 1.42, rw, .72,
         "　　手臂命令先改變【關節設定點】，再經伺服追蹤影響實際關節位置，因此預測狀態同時保留兩者。", 16)
    s.text(rx, 2.30, rw, .36, "增廣預測模型", 16, INK, True, "l", spacing=110)
    fh = formula(s, dirp / "式4_增廣預測模型.png", rx + .15, 2.70)
    iw = 5.30
    ih = iw * 2.55 / 5.50
    iy = 2.70 + fh + .28
    s.picture(dirp / "右_增廣狀態組成.png", rx + .05, iy, iw, ih)
    caption(s, rx, iy + ih + .05, rw, "增廣預測狀態與控制輸入之組成")
    rich(s, .65, 6.20, 12.0, .70,
         "　　末端位姿由預測的底盤位姿與實際關節位置重建，底盤與手臂因此經由同一個【末端追蹤目標】耦合；"
         "底盤側移時，手臂可調整構型使末端維持在同一目標。", 16)
    return s, dirp


def page01():
    """封面：沿用學姐模板封面物件；資訊底框縮短，右側放透明背景的紫色機器人模型。"""
    dirp = HERE / "第01頁"
    dirp.mkdir(exist_ok=True)
    s = d.Slide("封面", 0, 3, "", "", 25)
    f.cover(s)
    f.replace_text(f.find_text(s.root, "碩士論文預口試"), "碩士班研究生資格考試", 18, bold=True)
    info = next(sp for sp in s.tree.findall("p:sp", NS) if f.content(sp).startswith("指導教授"))
    f.replace_text(info, "指導教授：陳榮順 教授\n口試委員：\n報告者：陳文顥\n報告日期：", 18, spacing=150)
    f.set_rect(info, 2.02, 4.293, 6.6, 1.863)
    for sp in s.tree.iter(f"{{{NS['p']}}}sp"):  # 底框在群組內（群組位移 x −0.014 吋），用子座標設定
        nm = sp.find(".//p:cNvPr", NS).get("name")
        if nm == "矩形 18":                       # 淺紫資訊底框：右緣縮到約 8.95 吋，讓出機器人位置
            r = f.rect_of(sp)
            f.set_rect(sp, r[0], r[1], 8.95 + 0.014 - r[0], r[3])
    s.picture(HERE / "機器人模型圖" / "模型渲染_紫色.png", 9.05, 3.55, 3.55, 3.55)
    s.number = 1
    return s, dirp


def page19():
    dirp = HERE / "第19頁"
    s = frame("手臂設定點追蹤模型", 2, 19)
    lx, lw = .60, 6.35
    rich(s, lx, 1.42, lw, .72,
         "　　Lite 6 以位置命令驅動：控制器輸出【設定點變化率】，設定點積分後再由伺服追蹤。", 16)
    y = 2.24
    for head, png in [("逐軸一階追蹤模型", "式1_物理步追蹤模型.png"),
                      ("合成一個控制週期（5 個物理步）", "式2_控制週期合成.png"),
                      ("逐軸參數辨識（最小平方）", "式3_參數辨識.png")]:
        s.text(lx, y, lw, .36, head, 16, INK, True, "l", spacing=110)
        fh = formula(s, dirp / png, lx + .15, y + .38)
        y += .38 + fh + .22
    rx, rw = 7.15, 5.65
    iw = 5.45
    ih = iw * 2.95 / 4.6
    s.picture(dirp / "右_設定點追蹤響應.png", rx + (rw - iw) / 2, 1.40, iw, ih)
    caption(s, rx, 1.40 + ih + .03, rw, "設定點與實際關節位置之時間響應")
    rich(s, rx, 1.40 + ih + .45, rw, 1.30,
         "　　命令停止後設定點固定，關節仍會繼續追向設定點，因此【設定點變化率不等於關節速度】。"
         "預測起點採執行端回報的設定點，保留尚未完成的追蹤；追蹤係數與偏置由記錄資料逐軸辨識，並以時間分離的資料驗證預測誤差。", 16)
    return s, dirp


def page20():
    """目標函數：六項成本逐項展開（成本項｜展開式｜作用）。"""
    dirp = HERE / "第20頁"
    s = frame("目標函數", 2, 20)
    s.text(.60, 1.44, 1.30, .40, "完整成本", 16, INK, True, "l", valign="ctr", spacing=110)
    formula(s, dirp / "式1_完整成本.png", 1.85, 1.47, pt=20)
    s.text(6.55, 1.44, 1.80, .40, "末端六維殘差", 16, INK, True, "l", valign="ctr", spacing=110)
    formula(s, dirp / "式2_末端殘差.png", 8.35, 1.44, pt=20)
    x0, cw = .55, [1.70, 6.65, 3.95]
    y, hh, rh = 2.02, .38, .74
    for k, (t, w) in enumerate(zip(["成本項", "展開式", "作用"], cw)):
        xx = x0 + sum(cw[:k])
        s.rect(xx, y, w, hh, d.PURPLE, d.WHITE, .65)
        s.text(xx + .06, y, w - .12, hh, t, 15, d.WHITE, True, "l" if k else "ctr", valign="ctr", spacing=105)
    rows = [("底盤追蹤", "基本", "式3_底盤追蹤.png", "懲罰相對參考路徑的位置與朝向偏差；最後一步使用終端權重"),
            ("末端位姿追蹤", "基本", "式4_末端位姿追蹤.png", "位置（m）與姿態（rad）分開加權；經末端運動學同時調整底盤與手臂"),
            ("輸入大小", "基本", "式5_輸入大小.png", "懲罰底盤速度修正量與設定點變化率；修正量為零時底盤仍沿參考速度前進"),
            ("命令差分", "基本", "式6_命令差分.png", "抑制相鄰命令突變；第一步與預測起點前實際作用的命令比較"),
            ("構型引導", "依任務", "式7_構型引導.png", "以參考構型引導手臂分支，避免選到不利的逆運動學解"),
            ("避障鬆弛", "依任務", "式8_避障鬆弛.png", "啟用 CBF 時才有；權重越大，違反屏障條件的代價越高")]
    y += hh
    for i, (name, tag, png, note) in enumerate(rows):
        bg = "E5D4E7" if i % 2 == 0 else "F1E9F2"
        for k, w in enumerate(cw):
            s.rect(x0 + sum(cw[:k]), y, w, rh, bg, d.WHITE, .65)
        s.text(x0 + .04, y + .07, cw[0] - .08, .34, name, 15, INK, True, "ctr", valign="ctr", spacing=105)
        s.text(x0 + .04, y + .40, cw[0] - .08, .28, tag, 12, d.PURPLE if tag == "基本" else "6B5B7B", False, "ctr",
               valign="ctr", spacing=105)
        from PIL import Image
        wpx, hpx = Image.open(dirp / png).size
        fh = hpx * 19 / 34 / 300
        formula(s, dirp / png, x0 + cw[0] + .12, y + (rh - fh) / 2, pt=19)
        s.text(x0 + cw[0] + cw[1] + .08, y + .03, cw[2] - .14, rh - .06, note, 13, INK, False, "l", valign="ctr",
               spacing=110)
        y += rh
    return s, dirp


def page21():
    """限制條件與二次規劃：只留輪級限制與 QP 兩條公式，其餘限制用條列，滾動時域用流程圖。"""
    dirp = HERE / "第21頁"
    s = frame("限制條件與二次規劃", 2, 21)
    lx, lw = .60, 6.25
    s.text(lx, 1.42, lw, .36, "限制條件", 16, INK, True, "l", spacing=110)
    s.rect(lx, 1.84, lw, 2.05, "F3EEF7", "DCCFE8", .8)
    items = ["• 關節：實際位置與【設定點】都留在限位內並留餘量",
             "• 命令：速度、變化率與相鄰命令的變化都有上下限",
             "• 輪級：【平移與旋轉共用】四輪輪速與變化率上限",
             "• 避障：CBF 限制可加鬆弛，其餘硬限制不放寬"]
    rich(s, lx + .15, 1.98, lw - .30, 1.85, "\n".join(items), 16, spacing=165)
    s.text(lx, 4.15, lw, .36, "輪級限制（四輪十字配置）", 16, INK, True, "l", spacing=110)
    formula(s, dirp / "式1_輪級限制.png", lx + .15, 4.55)
    rx, rw = 7.15, 5.65
    s.text(rx, 1.42, rw, .36, "二次規劃（QP）", 16, INK, True, "l", spacing=110)
    fh = formula(s, dirp / "式5_二次規劃.png", rx + .15, 1.80)
    rich(s, rx, 1.80 + fh + .12, rw, .70,
         "　　末端殘差取一次近似後，成本為二次式、限制為線性，形成【凸二次規劃】。", 16)
    s.text(rx, 3.72, rw, .36, "滾動時域", 16, INK, True, "l", spacing=110)
    iw = 5.50
    s.picture(dirp / "右_滾動時域流程.png", rx + (rw - iw) / 2, 4.02, iw, iw * 1.95 / 4.9)
    rich(s, .65, 6.25, 12.0, .70,
         "　　手臂啟用時以 Goldfarb–Idnani 方法求解，必要時以 OSQP 備援；凸性只代表當次的近似問題，不代表原非線性問題全域凸。", 16)
    return s, dirp


PAGES = {1: page01, 15: page15, 16: page16, 17: page17, 18: page18, 19: page19, 20: page20, 21: page21}


def main(n):
    d.SLIDES.clear()
    s, dirp = PAGES[n]()
    tmp = Path(tempfile.mkdtemp(prefix="slidepv_", dir="/tmp/claude-1000/s/661634897369/scratchpad"))
    d.OUT = tmp
    d.TOTAL_SLIDES = 1
    d.DEST = tmp / f"預覽_第{n:02d}頁.pptx"
    real_number = s.number
    s.number = 1                      # 單頁檔案內部編號；頁碼文字已寫成 n/38
    d.write_deck()
    s.number = real_number
    subprocess.run(["soffice", "--headless", "--convert-to", "pdf", "--outdir", str(tmp), str(d.DEST)],
                   check=True, capture_output=True, timeout=180)
    pdf = d.DEST.with_suffix(".pdf")
    subprocess.run(["pdftoppm", "-r", "150", "-png", "-singlefile", str(pdf), str(tmp / "pv")], check=True)
    shutil.copy(d.DEST, dirp / d.DEST.name)
    shutil.copy(tmp / "pv.png", dirp / f"預覽_第{n:02d}頁.png")
    shutil.rmtree(tmp)
    print(dirp / f"預覽_第{n:02d}頁.png")


if __name__ == "__main__":
    main(int(sys.argv[1]))
