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
TOTAL = 37                      # 12/12 依 Howard 簡報 proporsal_chen.pptx（37 頁）； 12/06 晚操作策略設計與結果併為第 31 頁 ⇒ 38 頁； 12/06 原第 21 頁移到備用頁；底盤避障擴成第 21–23 頁（40 頁）；12/06 晚實驗設定與手臂模型驗證合併為第 29 頁 ⇒ 39 頁

spec = importlib.util.spec_from_file_location("tsai_format", ROOT / "預口試簡報/build_40_tsai_format.py")
f = importlib.util.module_from_spec(spec)
spec.loader.exec_module(f)
d = f.d
NS = d.NS
BLUE, INK = "4472C4", "202124"


def rich(s, x, y, w, h, text, size=16, align="l", spacing=135, valign=None):
    """文字框；【xx】轉成藍色粗體 run，其餘黑色。valign 給 "ctr" 時垂直置中（表格內用）。"""
    kw = dict(valign=valign) if valign else {}
    sp = s.text(x, y, w, h, " ", size, INK, False, align, spacing=spacing, **kw)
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
            # 12/12：Howard 簡報導覽列用「小結與未來工作」，不再改成「結論與未來工作」
        if tx == "/40":                 # 備用頁的頁碼為字串（如「備用 1」），不顯示總頁數
            f.replace_text(sp, "" if isinstance(number, str) else f"/{TOTAL}", 12, color="8B8B8B", bold=False)
        if isinstance(number, str) and tx == number and r:   # 備用頁頁碼文字較長：頁碼框往左加寬，避免直排
            f.set_rect(sp, r[0] - .80, r[1], r[2] + .80, r[3])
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


def page28():
    return divider(24, "實驗成果", "Experimental Results", 28, 3), HERE / "第28頁"


def page35():
    """結論與未來工作分隔頁：沿用學姐模板原「小結與未來工作」分隔頁（第 33 頁），中文改「結論與未來工作」（同導覽列用詞）。"""
    return divider(33, "結論與未來工作", "Conclusions and Future Works", 35, 4), HERE / "第35頁"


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
    for head, png in [("逐軸一階追蹤模型", "式1_取樣步追蹤模型.png"),
                      ("合成一個控制週期（m 個取樣步）", "式2_控制週期合成.png"),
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


def backup1():
    """備用頁 1（原第 21 頁）限制條件與二次規劃：只留輪級限制與 QP 兩條公式，其餘限制用條列，滾動時域用流程圖。"""
    dirp = HERE / "備用1_限制條件與二次規劃"
    s = frame("限制條件與二次規劃", 2, "備用 1")
    lx, lw = .60, 6.25
    s.text(lx, 1.42, lw, .36, "限制條件", 16, INK, True, "l", spacing=110)
    s.rect(lx, 1.84, lw, 2.05, "F3EEF7", "DCCFE8", .8)
    items = ["• 關節：實際位置與【設定點】都留在限位內並留餘量",
             "• 命令：速度、變化率與相鄰命令的變化都有上下限",
             "• 輪級：【平移與旋轉共用】四輪輪速與變化率上限",
             "• 避障：CBF 限制可加鬆弛，其餘硬限制不放寬"]
    rich(s, lx + .15, 1.87, lw - .30, 1.95, "\n".join(items), 16, spacing=165)
    s.text(lx, 4.15, lw, .36, "輪級限制（四輪十字配置）", 16, INK, True, "l", spacing=110)
    formula(s, dirp / "式1_輪級限制.png", lx + .15, 4.55)
    rx, rw = 7.15, 5.65
    s.text(rx, 1.42, rw, .36, "二次規劃（QP）", 16, INK, True, "l", spacing=110)
    fh = formula(s, dirp / "式5_二次規劃.png", rx + .15, 1.80)
    hy = 1.80 + fh + .28
    s.text(rx, hy, rw, .36, "滾動時域", 16, INK, True, "l", spacing=110)
    iw = rw
    s.picture(dirp / "右_滾動時域流程.png", rx, hy + .36, iw, iw * 1.95 / 4.9)
    rich(s, .65, 5.95, 12.05, .90,
         "　　末端殘差取一次近似後，成本為二次式、限制為線性，形成【凸二次規劃】，但凸性僅限當次的近似問題；"
         "手臂啟用時以 Goldfarb–Idnani【對偶作用集法】求解，必要時以 OSQP 備援。", 16)
    return s, dirp


def backup2():
    """備用頁 2：Mask R-CNN ResNet-50-FPN v2 推論架構（論文圖 3.6 內容，中文標注橫式重繪），委員問網路細節時用。"""
    dirp = HERE / "備用2_MaskRCNN推論架構"
    s = frame("Mask R-CNN 推論架構", 2, "備用 2")
    w = 12.25
    s.picture(dirp / "中_MaskRCNN推論架構.png", (d.W - w) / 2, 1.40, w, w * 1500 / 3675)
    rich(s, .65, 6.50, 12.0, .45,
         "　　沿用 Torchvision 實作與 COCO 初始權重，預測層改為 7 類（六類目標＋背景），再以 Isaac Sim 影像微調。", 16)
    return s, dirp


def table(s, x0, y, cw, heads, rows, hh=.40, rh=.66, size=15, align="l"):
    """紫色表頭、淺紫交錯列（同第 20 頁）；第一欄粗體置中，其餘欄可含【】藍字（align 為其餘欄對齊）。回傳表格底緣 y。"""
    for k, (t, w) in enumerate(zip(heads, cw)):
        xx = x0 + sum(cw[:k])
        s.rect(xx, y, w, hh, d.PURPLE, d.WHITE, .65)
        s.text(xx + .06, y, w - .12, hh, t, size, d.WHITE, True, "ctr" if k == 0 else align, valign="ctr", spacing=105)
    y += hh
    for i, row in enumerate(rows):
        bg = "E5D4E7" if i % 2 == 0 else "F1E9F2"
        for k, w in enumerate(cw):
            s.rect(x0 + sum(cw[:k]), y, w, rh, bg, d.WHITE, .65)
        s.text(x0 + .04, y, cw[0] - .08, rh, row[0], size, INK, True, "ctr", valign="ctr", spacing=105)
        for k in range(1, len(cw)):
            rich(s, x0 + sum(cw[:k]) + .06, y, cw[k] - .12, rh, row[k], size, align=align, spacing=115, valign="ctr")
        y += rh
    return y


def fig(s, path, x, y, w, cap, cap_w=None, cap_x=None):
    """論文圖：依寬度等比縮放，圖下置中標題（不加 [n]）。回傳標題底緣 y。"""
    from PIL import Image
    wpx, hpx = Image.open(path).size
    h = w * hpx / wpx
    s.picture(path, x, y, w, h)
    caption(s, x if cap_x is None else cap_x, y + h + .04, w if cap_w is None else cap_w, cap)
    return y + h + .34


LAYERS = [("障礙運動估測", "追蹤位置與速度"), ("候選運動評估", "交會時間與通行位置"),
          ("QP 內 CBF", "限制接近速度"), ("原始雷射防護", "未追蹤的近距離回波")]


def strip(s, active, y=1.40):
    """第 21–23 頁上方的四層避障流程帶（箭頭形色塊）；本頁講的層用紫底白字。"""
    x0, w, step, h = .55, 3.15, 3.03, .62
    for k, (t, sub) in enumerate(LAYERS):
        on = k in active
        x = x0 + k * step
        s.rect(x, y, w, h, d.PURPLE if on else "F3E8F3", None if on else "E5D4E7", .8,
               geom="homePlate" if k == 0 else "chevron")
        ink = d.WHITE if on else INK
        s.text(x + .30, y + .04, w - .60, .30, t, 14, ink, True, "ctr", spacing=105)
        s.text(x + .30, y + .32, w - .60, .26, sub, 12, ink, False, "ctr", spacing=105)
    return y + h


def down(s, cx, y, color="B9A3C9"):
    """流程圖往下的小箭頭（y 為箭頭頂端）。"""
    s.rect(cx - .11, y, .22, .16, color, None, .5, geom="downArrow")


def page21():
    """障礙感知與運動估測（論文 3.4 節開頭、3.4.1 節）：上方四層流程帶，左論文圖 3.3＋條列，右雷射處理流程圖。
    12/06 晚 Howard：用詞修順；公式拿掉，改成群集→卡爾曼的流程圖（舊公式版在 第21頁/舊版/）。
    再改：Howard「流程有點太簡略」⇒ 七列（步驟名＋兩行做法），依 scan_obstacle_tracker 實際步驟；底部四層分工句移到左下。"""
    dirp = HERE / "第21頁"
    s = frame("障礙感知與運動估測", 2, 21)
    strip(s, {0})
    lx, lw = .55, 6.25
    y = fig(s, dirp / "左_障礙追蹤卡爾曼循環.png", lx, 2.22, lw, "障礙追蹤之卡爾曼預測與量測更新循環")
    items = ["• 同一物件的表面點共用一個平移速度，不考慮旋轉與變形",
             "• 暫時被遮蔽時，以中心位移更新，軌跡只保留一段時間",
             "• 候選評估另以可見中心的【歷史位移】估計速度，不與 CBF 共用"]
    rich(s, lx + .05, y + .10, lw, 1.10, "\n".join(items), 15, spacing=140)
    rich(s, lx + .05, 5.95, lw, .80,
         "　　四層分工：候選評估調整【交會時間】與【通行位置】，\nCBF 限制【接近速度】，\n原始雷射防護處理未被追蹤的近距離回波。", 15, spacing=135)
    rx, rw = 7.05, 5.75
    s.text(rx, 2.18, rw, .36, "雷射處理流程", 16, INK, True, "l", spacing=110)
    rows = [("篩選轉換", "去除超出有效距離與打到機器人本身的回波，\n再轉到地圖座標"),
            ("扣除牆面", "落在地圖已知牆面附近的點先去掉，\n只留下未知物體的回波"),
            ("分群", "依掃描角度順序，相鄰兩點距離過大就切開；\n點數過少或範圍過大的群捨棄"),
            ("軌跡配對", "群集中心與既有軌跡一對一配對，距離過遠不配；\n新群建立軌跡，久未觀測即刪除"),
            ("卡爾曼更新", "以等速度模型預測，再用群集中心量測修正，\n得到中心位置與速度（左圖）"),
            ("動靜分類", "更新次數足夠，且速度與一段時間內淨位移的\n平均速度都超過門檻才判為動態，其餘為靜態"),
            ("輸出", "動態軌跡 → 候選評估；表面點 → CBF，\n靜態群的表面點與地圖牆面點速度為零")]
    lw_, rh, gap = 1.45, .50, .10
    for k, (t, txt) in enumerate(rows):
        y = 2.58 + k * (rh + gap)
        kal = t == "卡爾曼更新"
        s.rect(rx, y, lw_, rh, d.PURPLE if kal else "F3EEF7", None if kal else "DCCFE8", .8)
        s.text(rx, y, lw_, rh, t, 14, d.WHITE if kal else INK, True, "ctr", valign="ctr", spacing=105)
        s.text(rx + lw_ + .12, y, rw - lw_ - .12, rh, txt, 13, "333333", False, "l", valign="ctr", spacing=112)
        if k < len(rows) - 1:
            s.rect(rx + lw_ / 2 - .09, y + rh + .005, .18, .09, "B9A3C9", None, .5, geom="downArrow")
    return s, dirp


def page22():
    """候選運動評估與參考更新（論文 3.4.2–3.4.3 節）：左論文圖 3.4＋分圖說明，右最小間距餘量與評分。
    12/06 晚 Howard：拿掉參考速度重建公式（舊版在 第22頁/舊版/）。"""
    dirp = HERE / "第22頁"
    s = frame("候選運動評估與參考更新", 2, 22)
    strip(s, {1})
    lx, lw = .55, 6.25
    y = fig(s, dirp / "左_候選運動比較.png", lx, 2.22, lw,
            "候選運動比較：(a) 目前觀測　(b) 維持原速度　(c) 降低速度　(d) 側向避讓")
    items = ["• (b) 維持原速度：未來同一時刻與動態障礙物重疊",
             "• (c) 降低速度：底盤晚一點到，讓動態障礙物先過",
             "• (d) 側向避讓：底盤往旁邊偏移，從側邊通過"]
    rich(s, lx + .05, y + .12, lw, 1.10, "\n".join(items), 15, spacing=140)
    rx, rw = 7.05, 5.75
    s.text(rx, 2.18, rw, .36, "候選與最小間距餘量", 16, INK, True, "l", spacing=110)
    rich(s, rx, 2.56, rw, .95,
         "　　候選有維持、調速、左右側移與從障礙物後方繞過，\n"
         "依變化率限制產生未來位置；障礙物以歷史速度外推。", 15)
    fh = formula(s, dirp / "式1_最小間距餘量.png", rx + .15, 3.52)
    yy = 3.52 + fh + .12
    s.text(rx, yy, rw, .36, "評分與選擇", 16, INK, True, "l", spacing=110)
    rich(s, rx, yy + .38, rw, .95,
         "　　先以【地圖距離場】與未知靜態回波，排除會撞上的側移；\n"
         "在餘量非負候選中，選進度損失、側移與切換成本最低者；\n"
         "全部為負時，選間距最大者。", 15)
    rich(s, .65, 6.22, 12.0, .80,
         "　　選定的速度比例用來【縮放參考時間】，側移量逐步加入或收回，再由相鄰參考位姿重建參考速度；\n"
         "零速度候選只是讓參考停下，平台無法瞬間停止，仍須經 QP 與防護檢查。", 16)
    return s, dirp


def page23():
    """CBF 避障與原始雷射防護（論文 3.4.1、3.4.4–3.4.5 節）：左 CBF 條件、表面點小圖、防護限制，右自繪幾何示意＋防護求解。
    12/06 晚 Howard：「表面點放 23、不要那麼多公式」⇒ 兩組兩行公式各縮成一行，新增表面點小段（左_表面點示意.png），
    底部命令處理句移到口頭補充（四行公式版在 第23頁/舊版/）。"""
    dirp = HERE / "第23頁"
    s = frame("CBF 避障與原始雷射防護", 2, 23)
    strip(s, {2, 3})
    lx, lw = .55, 6.45
    s.text(lx, 2.18, lw, .36, "QP 內 CBF", 16, INK, True, "l", spacing=110)
    rich(s, lx, 2.54, lw, .62,
         "　　把與每個【表面點】的間距轉成速度限制，每個預測步都施加；\n可加鬆弛並以平方成本懲罰，線性化後直接放進 QP。", 15)
    formula(s, dirp / "式1_CBF條件.png", lx + .15, 3.26, pt=20)
    s.text(lx, 3.74, lw, .36, "CBF 的障礙物點：表面點", 16, INK, True, "l", spacing=110)
    s.picture(dirp / "左_表面點示意.png", lx + .05, 4.10, 2.6, 1.25)
    items = ["• 每群保留數個雷射打到的表面點",
             "• 動態群：表面點帶估計速度",
             "• 靜態群與地圖牆面點：速度為零",
             "• 不必再加整個物體的半徑"]
    rich(s, lx + 2.85, 4.22, lw - 2.85, 1.05, "\n".join(items), 14, spacing=125)
    s.text(lx, 5.42, lw, .36, "原始雷射防護", 16, INK, True, "l", spacing=110)
    rich(s, lx, 5.78, lw, .62,
         "　　用原始回波處理未被追蹤的障礙物，不經分群與表面點；\n只限制朝回波的接近速度，停止距離計入延遲、煞停與裕度。", 15)
    formula(s, dirp / "式2_原始雷射防護限制.png", lx + .15, 6.50, pt=20)
    rx, rw = 7.25, 5.55
    y = fig(s, dirp / "右_避障限制幾何示意.png", rx, 2.18, rw, "QP 內 CBF 與原始雷射防護之幾何示意")
    s.rect(rx, y + .04, rw, .80, "F3EEF7", "DCCFE8", .8)
    rich(s, rx + .12, y + .08, rw - .22, .72,
         "防護以固定次數的【半空間投影】求解並檢查殘差，\n仍不符合就停下；掃描更新不足時限速。", 14, spacing=130)
    return s, dirp


def page24():
    """視覺目標估測（論文 3.5.1–3.5.2 節）：左論文圖 2.6 遮罩示例，右估測流程＋時間對齊一條式。"""
    dirp = HERE / "第24頁"
    s = frame("視覺目標估測", 2, 24)
    fig(s, dirp / "左_六類目標預測遮罩示例.png", .55, 1.45, 6.25, "住宅實驗模型之六類目標預測遮罩示例（測試集影像）")
    rx, rw = 7.10, 5.70
    s.text(rx, 1.42, rw, .36, "目標估測流程", 16, INK, True, "l", spacing=110)
    s.rect(rx, 1.84, rw, 1.80, "F3EEF7", "DCCFE8", .8)
    items = ["1　以【Mask R-CNN】分割六類目標，只輸入 RGB 影像",
             "2　以遮罩選出有效深度點，再反投影成三維點",
             "3　依物件形狀擬合，估測位置、方向或開度",
             "4　以【觀測時刻】的機器人狀態，轉到世界座標"]
    rich(s, rx + .15, 1.90, rw - .25, 1.70, "\n".join(items), 15, spacing=160)
    s.text(rx, 3.95, rw, .36, "時間對齊", 16, INK, True, "l", spacing=110)
    fh = formula(s, dirp / "式1_觀測時刻座標轉換.png", rx + .15, 4.40)
    rich(s, rx, 4.40 + fh + .22, rw, .75, "　　深度點以影像擷取當時的底盤位姿與手臂構型轉換，\n而不是目前狀態；機器人邊走邊看時目標才不會錯位。", 15)
    # 底部：Mask R-CNN 簡化推論流程（12/06 晚 Howard：取代原底段文字；完整架構在備用 2）
    s.text(.65, 6.00, 3.2, .36, "Mask R-CNN 推論流程", 16, INK, True, "l", spacing=110)
    s.text(3.20, 6.02, 9.4, .34, "COCO 初始權重，以 Isaac Sim 影像微調；驗證限於模擬影像", 13, "555555", False, "l", spacing=110)
    steps = ["RGB 影像\n480×640", "ResNet-50＋FPN\n多尺度特徵", "RPN\n候選框", "RoIAlign\n每框取固定大小特徵", "類別、外框\n與遮罩"]
    aw, gap, y0, bh = .30, .06, 6.40, .62
    bw = (12.0 - 4 * (aw + 2 * gap)) / 5
    for k, t in enumerate(steps):
        x = .65 + k * (bw + aw + 2 * gap)
        last = k == len(steps) - 1
        s.rect(x, y0, bw, bh, d.PURPLE if last else "F3EEF7", None if last else "DCCFE8", .8)
        s.text(x, y0, bw, bh, t, 14, d.WHITE if last else INK, last, "ctr", valign="ctr", spacing=100)
        if not last:
            s.rect(x + bw + gap, y0 + (bh - .24) / 2, aw, .24, "B9A3C9", None, .5, geom="rightArrow")
    return s, dirp


def page25():
    """底盤選位與移動中接近（論文 3.5.3–3.5.4、3.6.1 節）：左論文圖 3.7（12/06 晚改用第八次進度報告第 6 頁選位圖重繪，含進入與後續路程），右選位與接近參考。
    12/06 晚 Howard「25」：用詞修順、手動斷行；選位段標出對應左圖候選。"""
    dirp = HERE / "第25頁"
    s = frame("底盤選位與移動中接近", 2, 25)
    fig(s, dirp / "左_底盤選位候選篩選與任務銜接.png", .40, 1.48, 5.25, "底盤選位之候選篩選與任務銜接俯視示意")
    rx, rw = 5.75, 7.05
    s.text(rx, 1.42, rw, .36, "操作選位", 16, INK, True, "l", spacing=110)
    rich(s, rx, 1.80, rw, 1.10,
         "　　由目標與家具幾何產生候選，先排除導航不可達、\n"
         "淨空不足、超出關節限制或無可行抓取構型者，如左圖 A 與 B；\n"
         "再依路程、【最小雅可比奇異值】、伸展程度與朝向評分，選出 C。", 16)
    formula(s, dirp / "式1_操作選位.png", rx + .15, 2.95)
    s.text(rx, 3.62, rw, .36, "移動中接近", 16, INK, True, "l", spacing=110)
    rich(s, rx, 4.00, rw, .75,
         "　　底盤參考來自【導航路徑】；手臂以五次平滑函數\n"
         "從起始構型展開到選位構型，後段再平滑併入抓取線。", 16)
    formula(s, dirp / "式2_手臂展開參考.png", rx + .15, 4.82)
    rich(s, .65, 6.10, 12.0, .80,
         "　　末端位姿與底盤接近程度都符合條件，才閉合夾爪，接著抬升或操作機構；\n"
         "手臂尚未到位時，底盤降速或延後進度；超出手臂可達範圍則停止並回報任務層。", 16)
    return s, dirp


def page26():
    """門與抽屜操作（論文 3.6.2–3.6.3 節）：左論文圖 3.8＋條列，右固定抓持變換與把手運動模型。
    12/06 晚 Howard「26」：用詞修順、手動斷行。"""
    dirp = HERE / "第26頁"
    s = frame("門與抽屜操作", 2, 26)
    y = fig(s, dirp / "左_門扇與抽屜操作俯視.png", .65, 1.45, 6.10, "門扇與抽屜操作之俯視示意")
    items = ["• 門角只用來產生參考，不是 QP 新增的控制輸入",
             "• 開門時在指定預測步加入六維位姿容許範圍",
             "• 回程關門：底盤繞鉸鏈共轉，末端與底盤相對位姿不變",
             "• 持物運送：改用【底盤相對目標】，底盤移動不影響相對誤差"]
    rich(s, .65, y + .08, 6.3, 1.35, "\n".join(items), 15, spacing=140)
    rx, rw = 7.25, 5.55
    s.text(rx, 1.42, rw, .36, "固定抓持變換", 16, INK, True, "l", spacing=110)
    fh = formula(s, dirp / "式1_固定抓持變換.png", rx + .15, 1.82)
    rich(s, rx, 1.82 + fh + .10, rw, .75, "　　抓持成立時記下把手到末端的相對位姿，\n之後末端參考隨把手位姿更新。", 15)
    yy = 1.82 + fh + .95
    s.text(rx, yy, rw, .36, "把手運動模型", 16, INK, True, "l", spacing=110)
    for lab, png in [("門扇", "式2_門扇把手圓弧.png"), ("抽屜", "式3_抽屜把手直線.png")]:
        yy += .46
        s.text(rx + .10, yy, .70, .36, lab, 15, INK, False, "l", valign="ctr", spacing=105)
        formula(s, dirp / png, rx + .85, yy + .01)
    rich(s, rx, yy + .55, rw, .75, "門扇：依量測門角推進參考。\n抽屜：由 TCP 沿滑軌的位移估計開度，\n　　　底盤同步移動，維持手臂伸展程度。", 15)
    rich(s, .65, 6.42, 12.0, .45,
         "　　控制假設抓持後的【相對位姿固定】，只在運動學層處理，接觸力與滑移未納入最佳化。", 16)
    return s, dirp


def page27():
    """執行補償與控制流程（論文 3.7 節）：左延遲前推與補償兩條式，右論文圖 3.9。
    12/06 晚 Howard「下一頁」：用詞修順、手動斷行；更正偏置估測為「閉爪後凍結」。"""
    dirp = HERE / "第27頁"
    s = frame("執行補償與控制流程", 2, 27)
    lx, lw = .60, 6.60
    s.text(lx, 1.42, lw, .36, "命令延遲前推", 16, INK, True, "l", spacing=110)
    rich(s, lx, 1.80, lw, 1.05,
         "　　新命令生效前，機器人仍依在途命令運動；\n"
         "因此先前推在途命令，以終點作為【預測起點】，\n"
         "參考也從生效時刻起算；住宅設定的延遲為 0.08 s。", 16)
    fh = formula(s, dirp / "式1_在途命令前推.png", lx + .15, 3.00)
    yy = 3.00 + fh + .10
    s.text(lx, yy, lw, .36, "模型偏置與末端補償", 16, INK, True, "l", spacing=110)
    rich(s, lx, yy + .38, lw, .75,
         "　　【偏置估測】修正狀態預測：門把接近時更新，閉爪後凍結；\n圓柱與抽屜接近末段，另以有界 TCP 位置積分修正命令目標。", 16)
    formula(s, dirp / "式2_有界TCP補償.png", lx + .15, yy + 1.20)
    rx, rw = 7.40, 5.45
    fig(s, dirp / "右_全身控制流程.png", rx, 1.42, rw, "全身預測控制之更新、求解與執行回授流程")
    rich(s, .65, 6.45, 12.0, .45,
         "　　手臂連桿與夾爪的淨空不放進 QP，改在執行前沿【停止軌跡】核對；停止與否看實際速度與保持時間。", 16)
    return s, dirp


def page29():
    """實驗設定與手臂模型驗證（論文 4.1、4.2 節）：12/06 晚 Howard「29 30 可以合併」，
    逐頁大綱原第 26 頁（實驗設定與評估指標）與第 27 頁（手臂執行模型驗證）併成一頁。
    左：表 4.2 精簡版＋共同設定與統計；右：論文圖 4.1＋表 4.3。"""
    dirp = HERE / "第29頁"
    s = frame("實驗設定與手臂模型驗證", 3, 29)
    lx, lw = .55, 6.10
    s.text(lx, 1.42, lw, .36, "實驗設計", 16, INK, True, "l", spacing=110)
    y = table(s, lx, 1.82, [1.25, 2.70, 2.15], ["實驗", "比較條件", "評估重點"],
              [["手臂模型", "三構型區域，各四段資料", "追蹤參數、短時預測"],
               ["導航方法", "三布局 × 20 路線、四方法", "到達、碰撞、淨空、時間"],
               ["導航模組", "20 條共同路線", "CBF、參考調整"],
               ["操作策略", "兩空間、兩策略、10 組位置", "任務與分段時間"],
               ["住宅整合", "兩格局、有／無行人、三配置", "完成情形、配置差異"]],
              hh=.38, rh=.44, size=13)
    s.text(lx, y + .18, lw, .36, "共同設定與統計", 16, INK, True, "l", spacing=110)
    rich(s, lx, y + .56, lw, 1.70,
         "• 物理步 0.01 s、控制週期 0.05 s、預測時域 1.0 s\n"
         "• 導航用 Gazebo；手臂與住宅操作用 Isaac Sim\n"
         "• 時間比較：配對的完成紀錄，Wilcoxon 符號秩檢定\n"
         "• 到達比較：McNemar 精確檢定\n"
         "• 位姿取自模擬器，未加里程漂移與感測雜訊", 15)
    rx, rw = 6.95, 5.95
    s.text(rx, 1.42, rw, .36, "手臂執行模型驗證", 16, INK, True, "l", spacing=110)
    rich(s, rx, 1.80, rw, .62,
         "　　三區時間常數 99.6–101.4 ms，共用 α＝0.09501；\n"
         "偏置隨構型而變，忽略時伸展區最差軸比直接積分還差。", 14)
    iw = 5.30
    yy = fig(s, dirp / "右_手臂辨識結果.png", rx + (rw - iw) / 2, 2.48, iw, "不同構型區域之手臂辨識結果", cap_w=rw, cap_x=rx)
    yy = table(s, rx, yy + .04, [2.35, 1.20, 1.20, 1.20], ["預測方式", "收合", "中間", "伸展"],
               [["直接積分", "5.89/7.22", "5.36/6.53", "6.45/7.64"],
                ["設定點模型，偏置為零", "1.08/3.60", "1.13/3.68", "2.37/【10.17】"],
                ["設定點模型＋區域偏置", "【0.28/0.91】", "【0.19/0.60】", "【0.25/0.86】"]],
               hh=.34, rh=.34, size=13, align="ctr")
    s.text(rx, yy + .02, rw, .28, "50 ms 關節預測 RMSE，平均/最差軸，單位 mrad；已知命令、無負載的離線預測",
           11, "555555", False, "ctr", spacing=105)
    return s, dirp


def page30():
    """動態導航比較與消融（論文 4.3 節）：左論文圖 4.2（三種布局）；右表 4.4＋4.5 合併為方法比較表、表 4.6 消融。
    論文圖 4.3 的數字已在表中，投影片不另放（版面放不下兩張圖＋兩張表）。"""
    dirp = HERE / "第30頁"
    s = frame("動態導航比較與消融", 3, 30)
    lx, lw = .40, 4.80
    iw = 4.65
    yy = fig(s, dirp / "左_三種導航布局.png", lx + (lw - iw) / 2, 1.40, iw, "三種導航布局與配置示例", cap_w=lw, cap_x=lx)
    rich(s, lx, yy + .02, lw, .62,
         "　　各布局 20 條路線；10 位行人 0.10–0.25 m/s\n穿越或對向交會、不主動讓路，另有未知靜態障礙。", 13)
    rx, rw = 5.40, 7.50
    s.text(rx, 1.42, 2.4, .36, "四種方法比較", 16, INK, True, "l", spacing=110)
    s.text(rx + 2.05, 1.46, rw - 2.05, .32, "各 60 條路線，共用 0.26 m/s 速限、掃描防護與輪級限制",
           12, "555555", False, "l", spacing=105)
    y = table(s, rx, 1.84, [1.00, .82, 1.22, 1.38, 1.33, .85, .90],
              ["方法", "到達", "無碰撞到達", "平均最小淨空", "防護介入比例", "曾碰撞", "到達時間"],
              [["GMPC", "【58】", "【52】", "【0.096 m】", "【0.348】", "7", "98.8 s"],
               ["MPPI", "41", "31", "−0.004 m", "0.699", "19", "108.5 s"],
               ["DWB", "44", "34", "−0.008 m", "0.453", "20", "82.3 s"],
               ["RPP", "50", "29", "−0.038 m", "0.535", "27", "87.9 s"]],
              hh=.38, rh=.36, size=13, align="ctr")
    s.text(rx, y + .02, rw, .28, "到達時間只計到達路線；15 條情境依 GMPC 未到達結果調降難度，結論限於調整後集合",
           11, "555555", False, "l", spacing=105)
    s.text(rx, y + .42, 2.6, .36, "CBF 與參考調整消融", 16, INK, True, "l", spacing=110)
    s.text(rx + 2.75, y + .46, rw - 2.75, .32, "多房間與辦公室各 10 條，共 20 條共同路線",
           12, "555555", False, "l", spacing=105)
    y = table(s, rx, y + .84, [1.85, .95, 1.40, 1.70, 1.60],
              ["配置", "到達", "無碰撞到達", "平均最小淨空", "防護介入比例"],
              [["完整方法", "20", "18", "0.122 m", "0.318"],
               ["移除 CBF", "19", "14", "【0.024 m】", "【0.396】"],
               ["移除參考調整", "19", "15", "0.064 m", "0.383"],
               ["僅速度調整", "18", "17", "0.119 m", "0.333"]],
              hh=.38, rh=.36, size=13, align="ctr")
    rich(s, rx, y + .10, rw, .62,
         "　　GMPC 到達與淨空較佳，但比 DWB、RPP 慢約 9–11 s；\n移除 CBF 後淨空變小，防護介入增加約 6.2 個百分點。", 14)
    return s, dirp


# ---------------------------------------------------------------- 影片嵌入（第 31 頁起）
from lxml import etree as LX                                           # noqa: E402

P14 = "http://schemas.microsoft.com/office/powerpoint/2010/main"
MEDIA_REL = "http://schemas.microsoft.com/office/2007/relationships/media"


def _relationships(items):
    """同 build_presentation.relationships，但 Type 若已是完整網址（影片的 media 關係）就照用。"""
    root = LX.Element(f"{{{d.REL}}}Relationships", nsmap={None: d.REL})
    for rid, typ, target in items:
        LX.SubElement(root, f"{{{d.REL}}}Relationship", Id=rid,
                      Type=typ if typ.startswith("http") else f"{NS['r']}/{typ}", Target=target)
    return d.xml(root)


d.relationships = _relationships

_TIMING = """<p:timing xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main"><p:tnLst><p:par>
<p:cTn id="1" dur="indefinite" restart="never" nodeType="tmRoot"><p:childTnLst>
<p:video><p:cMediaNode vol="80000"><p:cTn id="2" fill="hold" display="0"><p:stCondLst><p:cond delay="indefinite"/></p:stCondLst></p:cTn>
<p:tgtEl><p:spTgt spid="{id}"/></p:tgtEl></p:cMediaNode></p:video>
<p:seq concurrent="1" nextAc="seek"><p:cTn id="3" restart="whenNotActive" fill="hold" evtFilter="cancelBubble" nodeType="interactiveSeq">
<p:stCondLst><p:cond evt="onClick" delay="0"><p:tgtEl><p:spTgt spid="{id}"/></p:tgtEl></p:cond></p:stCondLst>
<p:endSync evt="end" delay="0"><p:rtn val="all"/></p:endSync><p:childTnLst>
<p:par><p:cTn id="4" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>
<p:par><p:cTn id="5" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>
<p:par><p:cTn id="6" presetID="2" presetClass="mediacall" presetSubtype="0" fill="hold" nodeType="clickEffect">
<p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst><p:cmd type="call" cmd="togglePause"><p:cBhvr>
<p:cTn id="7" dur="1" fill="hold"/><p:tgtEl><p:spTgt spid="{id}"/></p:tgtEl></p:cBhvr></p:cmd></p:childTnLst></p:cTn></p:par>
</p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn></p:par></p:childTnLst></p:cTn>
<p:nextCondLst><p:cond evt="onNext" delay="0"><p:tgtEl><p:spTgt spid="{id}"/></p:tgtEl></p:cond></p:nextCondLst></p:seq>
</p:childTnLst></p:cTn></p:par></p:tnLst></p:timing>"""


def video(s, mp4, poster, x, y, w, h, name):
    """嵌入影片：封面圖當 p:pic 的圖（LibreOffice 預覽與 PDF 顯示封面），PowerPoint 點擊播放（同 python-pptx add_movie 的結構）。"""
    mp4 = Path(mp4)
    s.picture(poster, x, y, w, h, alt=name)
    pic = s.tree.findall("p:pic", NS)[-1]
    key = str(mp4.resolve())
    if key not in d.MEDIA:
        d.MEDIA[key] = (f"proposal_{len(d.MEDIA) + 1:03}.mp4", mp4.read_bytes())
    mname = d.MEDIA[key][0]
    rv = f"rId{len(s.rels) + 1}"
    s.rels.append((rv, "video", "../media/" + mname))
    rm = f"rId{len(s.rels) + 1}"
    s.rels.append((rm, MEDIA_REL, "../media/" + mname))
    cnv = pic.find("p:nvPicPr/p:cNvPr", NS)
    LX.SubElement(cnv, f"{{{NS['a']}}}hlinkClick", {f"{{{NS['r']}}}id": "", "action": "ppaction://media"})
    nvpr = pic.find("p:nvPicPr/p:nvPr", NS)
    LX.SubElement(nvpr, f"{{{NS['a']}}}videoFile", {f"{{{NS['r']}}}link": rv})
    ext = LX.SubElement(LX.SubElement(nvpr, f"{{{NS['p']}}}extLst"), f"{{{NS['p']}}}ext",
                        uri="{DAA4B4D4-6D71-4841-9C94-3DE7FCFB9230}")
    LX.SubElement(ext, f"{{{P14}}}media", {f"{{{NS['r']}}}embed": rm}, nsmap={"p14": P14})
    s.root.append(LX.fromstring(_TIMING.replace("{id}", cnv.get("id"))))


def _add_mp4_type(path):
    """write_deck 的 [Content_Types].xml 沒有 mp4；有影片時補上 Default mp4。"""
    import zipfile
    with zipfile.ZipFile(path) as z:
        items = [(i.filename, z.read(i.filename)) for i in z.infolist()]
    if not any(n.endswith(".mp4") for n, _ in items):
        return
    tmp = path.with_suffix(".tmp")
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
        for n, data in items:
            if n == "[Content_Types].xml" and b'Extension="mp4"' not in data:
                data = data.replace(b"<Default ", b'<Default Extension="mp4" ContentType="video/mp4"/><Default ', 1)
            z.writestr(n, data)
    tmp.replace(path)


def page31():
    """操作策略比較（論文 4.1.2、4.4 節）：12/06 晚 Howard「可以放 2d 影片同時兩台開始跑得比較嘛 我想要結果也放這一頁」
    ⇒ 設計與結果併成一頁（主流程 38 頁）。左：受限空間同一組物件位置之兩策略同時出發俯視重播（實驗紀錄，第31頁/產生兩策略同時出發影片.py）；
    右：策略定義與比較設計、完整任務時間表（論文表 4.7）、分段節省（表 4.8）與解讀範圍。設計版在 第31頁/舊版/。"""
    dirp = HERE / "第31頁"
    s = frame("操作策略比較", 3, 31)
    lx, lw = .40, 6.95
    vh = lw * 1080 / 1500
    video(s, dirp / "左_兩策略同時出發_俯視重播.mp4", dirp / "左_兩策略同時出發_封面.png", lx, 1.40, lw, vh,
          "受限空間兩策略同時出發俯視重播")
    caption(s, lx, 1.40 + vh + .04, lw, "受限空間同一組物件位置之兩策略俯視重播，20 倍速播放")
    s.text(lx, 1.40 + vh + .34, lw, .26, "軌跡取自實驗紀錄；圓為底盤，線段為手臂末端的平面投影",
           11, "555555", False, "ctr", spacing=105)

    rx, rw = 7.60, 5.30
    s.text(rx, 1.42, rw, .36, "策略與比較設計", 16, INK, True, "l", spacing=110)
    rich(s, rx, 1.80, rw, 1.30,
         "• 移動中操作：接近與展臂、離開與收臂重疊\n"
         "• 停車操作：底盤停穩才展臂，收臂停穩才行進\n"
         "• 同一全身控制器；門與抽屜接觸段都允許協同\n"
         "• 一般與受限空間各 10 組茶几圓柱位置，成對比較", 14)
    s.text(rx, 3.22, rw, .36, "完整任務時間", 16, INK, True, "l", spacing=110)
    y = table(s, rx, 3.60, [1.00, 1.45, 1.45, 1.40], ["空間", "移動中操作", "停車操作", "縮短比例"],
              [["一般", "【319.2 s】", "375.6 s", "【15.0%】"],
               ["受限", "【327.6 s】", "380.1 s", "【13.8%】"]],
              hh=.36, rh=.38, size=13, align="ctr")
    s.text(rx, y + .02, rw, .28, "各 10 對平均；兩空間都是 10 對全部移動中較快，Wilcoxon p≈0.002",
           11, "555555", False, "l", spacing=105)
    s.text(rx, y + .42, rw, .36, "分段節省", 16, INK, True, "l", spacing=110)
    rich(s, rx, y + .80, rw, .92,
         "　　節省集中在【抽屜取筆】與【圓柱取放】兩段，\n"
         "約 21–24 s 與 12–14 s；這兩段有多次接近、展臂、\n"
         "放置與收臂，移動中操作能與底盤行進重疊。", 14)
    s.text(rx, y + 1.78, rw, .28, "兩策略共用全身控制器，時間差反映運動安排；只比較完成案例",
           11, "555555", False, "l", spacing=105)
    return s, dirp


def page32():
    """住宅整合任務（論文 4.5.1、4.5.2 節）：12/07 Howard「影片」「我要ab格局的」⇒ 上方放兩格局同時起播之俯視重播
    （有行人、移動中操作、第 1 組圓柱位置；第32頁/產生兩格局影片.py），取代論文圖 4.6、4.7（舊版在 第32頁/舊版/）；
    右上比較設定；下方表 4.10 成對時間差＋結果。表 4.9 平均值放口頭補充。"""
    dirp = HERE / "第32頁"
    s = frame("住宅整合任務", 3, 32)
    lx, vw = .42, 9.30
    vh = vw * 610 / 1860
    video(s, dirp / "上_兩格局_俯視重播.mp4", dirp / "上_兩格局_封面.png", lx, 1.40, vw, vh, "兩種住宅格局俯視重播")
    caption(s, lx, 1.40 + vh + .04, vw, "兩種住宅格局有行人之移動中操作俯視重播，軌跡取自實驗紀錄，20 倍速播放")

    tx = 9.98
    tw = 12.93 - tx
    s.text(tx, 1.42, tw, .36, "比較設定", 16, INK, True, "l", spacing=110)
    rich(s, tx, 1.80, tw, 2.70,                      # 13 pt 實測行高約 0.295 吋
         "• 兩格局 × 有／無行人\n• 各 10 組圓柱位置\n"
         "• 4 位行人往返，\n　碰觸即中止任務\n"
         "• 格局二初測後調整過\n　一次客廳開口\n"
         "• 反應式控制：Holistic\n　移植，無多步預測\n　與家具屏障", 13)

    y0 = 4.95
    cw = [1.85, 1.95, 1.15, 2.15, 1.15, 1.05]       # 與影片同寬 9.30 吋
    y = table(s, lx, y0, cw, ["條件", "移動中減停車", "p", "反應式減移動中", "p", "配對數"],
              [["格局一無行人", "【−56.3 s】", "0.002", "1.6 s", "0.084", "10"],
               ["格局一有行人", "【−23.6 s】", "0.006", "3.0 s", "0.922", "10"],
               ["格局二無行人", "【−53.3 s】", "0.002", "0.3 s", "0.492", "10"],
               ["格局二有行人", "【−65.8 s】", "0.002", "2.1 s", "0.844", "8"]],
              hh=.36, rh=.31, size=13, align="ctr")
    s.text(lx, y + .02, sum(cw), .28, "相同情境配對完成案例之平均差，Wilcoxon 檢定；只比較完成案例，不推論可靠性",
           11, "555555", False, "l", spacing=105)
    s.text(tx, y0 - .02, tw, .36, "結果", 16, INK, True, "l", spacing=110)
    rich(s, tx, y0 + .36, tw, 1.18,
         "• 移動中比停車快\n　【23.6–65.8 s】\n"
         "• 反應式與移動中\n　四條件皆【無顯著差異】", 13)
    return s, dirp

def page33():
    """代表案例：12/07 晚 Howard「33代表案例我想放受限空間的」⇒ 改為受限空間、移動中操作、第 1 組物件位置
    （論文圖 4.5 同一筆，325.1 s，無行人）。左：Isaac Sim 跟車視角重播影片（第33頁/算圖_代表案例.sh 擺位算圖＋
    產生代表案例影片.py，8 倍速）＋終態數值表（定義同論文 4.5.3 節）；右：同一筆的全身運動圖（畫法同論文圖 4.8，
    第33頁/產生受限空間代表案例圖.py）。原格局一有行人版（論文 4.5.3 節代表案例）在 第33頁/舊版/。"""
    dirp = HERE / "第33頁"
    s = frame("代表案例", 3, 33)
    lx, vw = .40, 7.25
    vh = vw * 720 / 1280
    video(s, dirp / "舊版/左_代表案例_跟車重播_受限空間.mp4", dirp / "舊版/左_代表案例_封面_受限空間.png", lx, 1.40, vw, vh, "代表案例跟車視角重播")
    caption(s, lx, 1.40 + vh + .04, vw, "受限空間之移動中操作代表案例，跟車視角重播，8 倍速播放")
    s.text(lx, 1.40 + vh + .34, vw, .26, "依實驗狀態紀錄於 Isaac Sim 逐格擺位算圖，非重新執行",
           11, "555555", False, "ctr", spacing=105)
    table(s, lx, 6.16, [1.45, 1.55, 1.50, 1.20, 1.55], ["完整任務", "物件收納", "底盤返回偏差", "門角", "抽屜剩餘開度"],
          [["325.1 s", "兩物件皆入盒", "0.232 m", "2.01°", "2.87 mm"]], hh=.30, rh=.34, size=13, align="ctr")

    rx = 7.95
    iw = 4.50
    yy = fig(s, dirp / "舊版/右_受限空間代表案例全身運動.png", rx + (12.93 - rx - iw) / 2, 1.40, iw,
             "受限空間代表案例之底盤軌跡、速度與手臂伸出", cap_w=12.93 - rx, cap_x=rx)
    rich(s, rx, yy + .02, 12.93 - rx, .30, "開門、取放圓柱與回程關門時，【底盤多仍在移動】", 13, align="ctr")
    return s, dirp

def page33_nocurve():
    """第 33 頁 B 版（12/07 晚 Howard 問「為什麼要放那個曲線圖時間圖」）：不放全身運動曲線圖，影片放大；
    右欄改為終態表與各階段底盤移動時間比例（由同一筆紀錄算出，平滑後速度 > 0.02 m/s 的時間占比）。"""
    dirp = HERE / "第33頁"
    s = frame("代表案例", 3, 33)
    lx, vw = .40, 9.00
    vh = vw * 720 / 1280
    video(s, dirp / "舊版/左_代表案例_跟車重播_受限空間.mp4", dirp / "舊版/左_代表案例_封面_受限空間.png", lx, 1.40, vw, vh, "代表案例跟車視角重播")
    caption(s, lx, 1.40 + vh + .04, vw, "受限空間之移動中操作代表案例，跟車視角重播，8 倍速播放")
    s.text(lx, 1.40 + vh + .34, vw, .26, "依實驗狀態紀錄於 Isaac Sim 逐格擺位算圖，非重新執行",
           11, "555555", False, "ctr", spacing=105)
    rx = 9.68
    cw = [1.75, 12.93 - rx - 1.75]
    s.text(rx, 1.42, sum(cw), .36, "終態", 16, INK, True, "l", spacing=110)
    y = table(s, rx, 1.80, cw, ["項目", "數值"],
              [["完整任務", "325.1 s"], ["物件收納", "兩物件皆入盒"], ["底盤返回偏差", "0.232 m"],
               ["門角", "2.01°"], ["抽屜剩餘開度", "2.87 mm"]], hh=.32, rh=.32, size=13, align="ctr")
    s.text(rx, y + .20, sum(cw), .36, "底盤移動時間比例", 16, INK, True, "l", spacing=110)
    y = table(s, rx, y + .58, cw, ["階段", "比例"],
              [["開門", "【85%】"], ["取放圓柱", "【100%】"], ["抽屜取筆", "41%"], ["關抽屜", "31%"], ["回程關門", "【68%】"]],
              hh=.32, rh=.32, size=13, align="ctr")
    s.text(rx, y + .02, sum(cw), .28, "各階段中底盤仍在移動的時間占比", 11, "555555", False, "l", spacing=105)
    return s, dirp

def page34():
    """計算效能、失敗案例與限制（論文 4.6 節）：左上表 4.11 控制更新耗時＋實機移轉說明、左下研究限制（表 4.13 精簡，
    詳細驗證範圍留給第 36 頁結論表 5.1）；右欄任務失敗情形：移動中操作四類（4.6.2 節正文）＋表 4.12 反應式控制。
    論文未寫各類失敗次數（12/01 規則），投影片也不放。"""
    dirp = HERE / "第34頁"
    s = frame("計算效能、失敗案例與限制", 3, 34)
    lx, lw = .45, 5.95
    s.text(lx, 1.42, lw, .36, "控制更新耗時", 16, INK, True, "l", spacing=110)
    s.text(lx, 1.80, lw, .28, "住宅整合代表案例（格局一有行人），狀態送入至取得控制結果，單位 ms",
           11, "555555", False, "l", spacing=105)
    y = table(s, lx, 2.12, [1.45, 1.10, 1.05, 1.30, 1.05], ["階段", "更新次數", "中位數", "第 95 百分位", "最大值"],
              [["門把接近", "366", "13.3", "29.2", "33.4"],
               ["開門", "189", "41.0", "【54.9】", "59.2"]],
              hh=.36, rh=.36, size=13, align="ctr")
    rich(s, lx, y + .12, lw, .95,
         "• 開門第 95 百分位超過【50 ms 控制週期】\n"
         "• 模擬時間／主機時間比約 0.599，且分階段配速\n"
         "　⇒ 不主張已達成一倍速實機閉迴路控制", 14)
    s.text(lx, 4.50, lw, .36, "研究限制", 16, INK, True, "l", spacing=110)
    rich(s, lx, 4.88, lw, 1.80,
         "• 位姿與感測：理想里程、無雜訊雷射\n"
         "• 感知：分割模型只用模擬影像訓練與測試\n"
         "• 抓持：固定連接，未驗證摩擦抓持與滑移\n"
         "• 手臂模型：無負載、固定驅動增益\n"
         "• 住宅只有兩種格局，格局二通路經調整", 14)

    rx = 6.75
    rw = 12.93 - rx
    s.text(rx, 1.42, rw, .36, "任務失敗情形", 16, INK, True, "l", spacing=110)
    s.text(rx, 1.84, rw, .32, "移動中操作", 14, d.PURPLE, True, "l", spacing=105)
    rich(s, rx, 2.16, rw, .62,
         "• 關抽屜夾持偏離　　　• 筆的可達性不足\n"
         "• 行人接觸　　　　　　• 開門求解或幾何檢查未通過", 14)
    s.text(rx, 2.88, rw, .28, "底盤與手臂同時運動時，仍須兼顧接近時機與幾何餘量",
           11, "555555", False, "l", spacing=105)
    s.text(rx, 3.24, rw, .32, "反應式控制", 14, d.PURPLE, True, "l", spacing=105)
    y = table(s, rx, 3.58, [2.05, rw - 2.05], ["觀察情形", "幾何條件與影響"],
              [["茶几與門旁\n淨空不足", "預測停止位置未滿足【100 mm】底盤淨空，\n無法通過接近檢查"],
               ["停於安全層邊界", "防護限制與目標接近需求不相容，\n無法繼續推進"],
               ["回程門把\n夾持偏離", "手指掃動門把，\n未建立操作所需的夾持狀態"],
               ["運送持物\n條件不成立", "未持續滿足持物狀態判定，\n影響後續收納"]],
              hh=.36, rh=.58, size=13)
    s.text(rx, y + .04, rw, .28, "反應式控制的 QP 無家具最近點屏障與開門接觸位姿限制；防護拒絕不視為已發生碰撞",
           11, "555555", False, "l", spacing=105)
    return s, dirp


def page33_two():
    """第 33 頁（12/07 晚 Howard「感覺還是要有動態障礙物的版本 然後 希望還加上鏡頭跟遮罩辨識畫面」「代表案例那一頁放兩個影片就好」
    「我要受限空間 跟有動態障礙物兩者都要有辨識畫面」）：只放兩支影片。左＝受限空間（論文圖 4.5 同一筆，無行人），
    右＝格局一有行人（論文 4.5.3 節代表案例）；每支上半為跟車視角、下半為手腕相機與遮罩辨識（第33頁/產生辨識重播影片.py）。
    前一版（受限空間跟車影片＋終態與移動比例表、曲線圖版）在 第33頁/舊版/。"""
    dirp = HERE / "第33頁"
    s = frame("代表案例", 3, 33)
    vw = 5.45
    vh = vw * 1200 / 1280
    gap = .55
    x0 = .40 + (12.53 - 2 * vw - gap) / 2
    for k, (stem, name, cap) in enumerate([("左_受限空間_辨識重播", "受限空間代表案例重播", "受限空間之移動中操作，完整任務 325.1 s"),
                                           ("右_有行人_辨識重播", "有行人代表案例重播", "格局一有行人之移動中操作，完整任務 343.8 s")]):
        x = x0 + k * (vw + gap)
        video(s, dirp / f"{stem}.mp4", dirp / f"{stem}_封面.png", x, 1.40, vw, vh, name)
        caption(s, x, 1.40 + vh + .04, vw, cap)
    s.text(.40, 1.40 + vh + .36, 12.53, .26,
           "上：跟車視角（紫色圓柱為行人）；下：手腕相機與遮罩辨識。依實驗狀態紀錄於 Isaac Sim 逐格擺位算圖並以同一分割模型推論，非重新執行；8 倍速",
           11, "555555", False, "ctr", spacing=105)
    return s, dirp

def page36():
    """結論（論文第五章 5.1 節與結語）：上方兩行總述；中間論文表 5.1（四項主要結果與驗證範圍）；
    下方兩點：反應式控制比較的結論與適用範圍。第 9 頁口頭補充說「四項貢獻放在結論頁再整理」。"""
    dirp = HERE / "第36頁"
    s = frame("結論", 4, 36)
    x0, wd = .45, 12.43
    rich(s, x0, 1.42, wd, .70,
         "　　本研究以【W-GMPC 全身控制】將底盤導航、手臂設定點追蹤、障礙預測、視覺目標估測與機構約束\n"
         "整合於同一控制架構，完成住宅中開門、取物收納、抽屜開關與回程關門的串接。", 15)
    y = table(s, x0, 2.30, [1.65, 6.35, 4.43], ["評估項目", "主要結果", "驗證範圍"],
              [["執行模型", "50 ms 預測之平均關節 RMSE 由直接積分的 5.36–6.45 mrad\n降至設定點模型結合區域偏置的【0.19–0.28 mrad】",
                "三構型區域的獨立測試資料；\n使用已知作用命令進行離線預測"],
               ["動態導航", "到達【58/60】條、無碰撞到達【52/60】條；\n其他方法無碰撞到達 MPPI 31 條、DWB 34 條、RPP 29 條",
                "三種布局、四種方法及共用防護；\n採調整後的情境集合"],
               ["操作策略", "移動中操作相較停車操作，平均任務時間\n一般空間縮短【15.0%】、受限空間縮短【13.8%】",
                "共用全身控制器；\n比較完成任務案例的運動安排"],
               ["住宅整合", "開門、取物收納、抽屜開關與回程關門串接；\n移動中操作相較停車操作成對平均縮短【23.6–65.8 s】",
                "兩種格局及有、無行人條件；\n時間比較限配對完成案例"]],
              hh=.42, rh=.80, size=15)
    rich(s, x0, y + .18, wd, .70,
         "• 與 Holistic 移植之反應式控制相比，完成時間無顯著差異；差別在家具淨空與接觸限制等幾何條件\n"
         "• 成果適用於所測模擬場景、既定機構先驗與固定連接持物；實體抓持、未見場景與完整即時控制為後續重點", 14)
    return s, dirp


def page37():
    """未來工作（論文 5.2 節）：比照學姐第 35 頁（四個六角形＋四個說明框；做法同 預口試簡報/build_40_tsai_format.py 的 future()），
    四框依論文 5.2.1 實機模型辨識與即時控制、5.2.2 真實抓持與接觸動態、5.2.3 視覺感知與任務泛化，
    第四框取 5.2 節首段與 5.2.1、5.2.3 中「固定條件分別比較各設計」的部分（補償與比較之獨立驗證）。"""
    dirp = HERE / "第37頁"
    s = d.Slide("未來工作", 4, 1, "", "", 55)
    s.number = 37
    f.use_original(s, 35)
    boxes = [("優化 RC 熱網路結構與參數", "實機模型辨識與即時控制\n重新辨識追蹤動態與命令延遲\n完整流程對 50 ms 週期即時驗證"),
             ("改進 PINN 隱藏層架構", "真實抓持與接觸動態\n納入摩擦、接觸位置與滑移\n門與抽屜操作加入力或柔順控制"),
             ("整合至閉迴路控制架構", "補償與比較之獨立驗證\n偏置估測與 TCP 積分各自啟停比較\n評估納入終態、碰撞與未完成原因"),
             ("驗證模型", "視覺感知與任務泛化\n實體 RGB-D 影像與標定誤差、遮蔽\n線上機構估測，擴充格局與行人互動")]
    for sp in list(s.tree):
        t = f.content(sp)
        if LX.QName(sp).localname in {"pic", "grpSp"}:
            s.tree.remove(sp)
            continue
        if t.startswith("*TCN") or t in {"35", "/36"}:
            s.tree.remove(sp)
            continue
        for prefix, value in boxes:
            if t.startswith(prefix):
                f.replace_text(sp, value, size=16, color=d.DARK, spacing=125)
                for pp in sp.findall("p:txBody/a:p", NS)[1:]:          # 第一行粗體標題，其餘一般字重（同學姐原頁）
                    for r in pp.findall("a:r/a:rPr", NS):
                        r.set("b", "0")
    hexagons = [sp for sp in s.tree.findall("p:sp", NS)
                if sp.find("p:spPr/a:prstGeom", NS) is not None and sp.find("p:spPr/a:prstGeom", NS).get("prst") == "hexagon"]
    ordered = sorted(hexagons, key=lambda sp: (round(f.rect_of(sp)[1], 1), f.rect_of(sp)[0]))
    for sp, text in zip(ordered, ["控制", "感知", "抓持", "驗證"]):
        x, y, w, h = f.rect_of(sp)
        s.text(x, y + h / 2 - .24, w, .48, text, 18, d.WHITE, True, "ctr", "ctr")
    s.rels = [r for r in s.rels if r[1] != "image"]
    for key in list(d.MEDIA):
        if key.startswith("template:"):
            d.MEDIA.pop(key)
    f.footer(s)
    for sp in s.tree.findall("p:sp", NS):                              # 導覽列與頁碼：同 frame()
        tx = f.content(sp)
        r = f.rect_of(sp)
        if r and abs(r[1]) < .01:
            if tx == "實驗場域":
                f.replace_text(sp, "研究系統")
            if tx == "小結與未來工作":
                f.replace_text(sp, "結論與未來工作")
        if tx == "/40":
            f.replace_text(sp, f"/{TOTAL}", 12, color="8B8B8B", bold=False)
    s.title = "未來工作"
    s.cs.set("name", s.title)
    return s, dirp


def page37_deep():
    """未來工作（12/07 Howard「我覺得要更深入一點」）：六角形版只有方向名稱與兩行，改成表格，每個方向寫
    本研究目前的限制（附第四章數字）→ 後續做法 → 驗證方式。內容依論文 5.2 節，限制取自 4.6 節與表 4.13。
    六角形版（比照學姐第 35 頁）保留為 "37六角形版"，預覽在 第37頁/舊版/。"""
    dirp = HERE / "第37頁"
    s = frame("未來工作", 4, 37)
    x0, wd = .45, 12.43
    rich(s, x0, 1.40, wd, .36,
         "　　由三個方向延伸，並固定任務條件與控制配置，分別檢查模型、控制與任務安排的影響。", 14)
    table(s, x0, 1.90, [1.65, 3.45, 3.85, 3.48], ["方向", "本研究目前的限制", "後續做法", "驗證方式"],
          [["實機模型\n與即時控制",
            "開門 p95 為【54.9 ms】超過 50 ms；\n模擬／主機時間比 0.599；\n手臂無負載，理想里程與無雜訊雷射",
            "依構型、負載與方向重新辨識追蹤與延遲；\n矩陣重用、初值延續與限制數量管理；\n改用輪編碼器里程並加入雷射雜訊",
            "獨立資料之單步與多步預測殘差；\n完整流程耗時對 50 ms 週期；\n輪滑與里程漂移的影響"],
           ["真實抓持\n與接觸動態",
            "抓持成立後以【固定連接】持物；\n門與抽屜以位置追蹤操作；\n碰撞預測未完整納入手臂與持物",
            "加入摩擦、接觸位置與相對滑移；\n門與抽屜操作加入力或柔順控制；\n納入手臂、夾爪與持物的掃掠範圍",
            "由夾爪位置、接觸力與相對運動\n判定抓持建立、搬運與失去；\n細長物件與不同把手的夾持範圍"],
           ["視覺感知\n與任務泛化",
            "分割只用【模擬影像】訓練，IoU 0.7642；\n鉸鏈、滑軌與物件尺寸為既定先驗；\n兩種格局，行人為簡化幾何模型",
            "實體 RGB-D 影像、標定誤差與遮蔽；\n量測不確定性傳到選位與接近參考；\n多視角觀測與線上機構估測",
            "分割品質、三維目標誤差與\n操作表現分別評估；\n更多格局、家具與行人互動"],
           ["補償與比較\n之獨立驗證",
            "偏置觀測、多步預測與 TCP 積分\n【未做配對消融】；反應式比較\n無法分離預測時域與個別限制",
            "偏置估測與 TCP 積分分別啟用、停用；\n外部方法對齊參考、命令模型與\n幾何限制，再單獨改變一項設計",
            "預測殘差、末端到位誤差與命令變化；\n除完成時間外，涵蓋操作終態、\n碰撞與未完成原因"]],
          hh=.40, rh=1.08, size=13)
    return s, dirp


def page37_concise():
    """未來工作精簡版（12/07 Howard「我也要精簡板的未來工作 ppt 有點設計感 不用跟學姐一樣」）。
    第二版（Howard「下面感覺怪怪的」）：拿掉下方箭頭時間軸（四項是並行方向，不是先後順序），
    「本研究｜模擬住宅 → 實際住宅環境」改成上方一排標籤；四張卡片拉高，底部淺紫「現況」帶寫出對應的本研究限制（第四章數字）。
    全用 PowerPoint 原生圖形，可直接編輯。"""
    dirp = HERE / "第37頁"
    s = frame("未來工作", 4, 37)
    LIGHT, LINE = "D9C2DC", "E2D3E5"
    s.rect(.75, 1.45, 2.55, .48, d.PALE, LINE, 1.0, geom="roundRect")
    s.text(.75, 1.45, 2.55, .48, "本研究｜模擬住宅", 15, d.PURPLE, True, "ctr", "ctr", spacing=100)
    s.rect(3.45, 1.55, .80, .28, LIGHT, geom="rightArrow")
    s.rect(4.40, 1.45, 2.40, .48, d.PURPLE, geom="roundRect")
    s.text(4.40, 1.45, 2.40, .48, "實際住宅環境", 15, d.WHITE, True, "ctr", "ctr", spacing=100)
    s.text(7.00, 1.49, 5.6, .40, "補強控制、抓持與感知，最後部署實機", 14, "62616A", False, "l", "ctr", spacing=100)
    cards = [("01", "控制", "完整控制流程即時化", ["矩陣重用與初值延續", "控制更新在 50 ms 內"], "開門更新 p95 為 54.9 ms"),
             ("02", "抓持", "真實抓持與接觸動態", ["摩擦、滑移與接觸力", "門與抽屜柔順控制"], "抓持後以固定連接持物"),
             ("03", "感知", "視覺感知與任務泛化", ["實體 RGB-D 影像", "線上估測門與抽屜機構"], "分割只用模擬影像訓練"),
             ("04", "部署實機", "實體平台整合與驗證", ["重新辨識追蹤與延遲", "輪式里程與實體感測"], "目前只在模擬中驗證")]   # 12/07 Howard「有一個要換成部屬實機」：取代原「驗證」
    x0, gap, cw, top, ch = .75, .30, 2.725, 2.45, 3.70
    for k, (num, key, sub, pts, now) in enumerate(cards):
        x = x0 + k * (cw + gap)
        last = k == len(cards) - 1                                     # 部署實機＝接到「實際住宅環境」的最後一步：紫色外框強調
        s.rect(x, top, cw, ch, d.WHITE, d.PURPLE if last else LINE, 2.0 if last else 1.0)
        s.rect(x, top, cw, .09, d.PURPLE)
        s.text(x + .18, top + .25, 1.0, .66, num, 32, LIGHT, True, "l", spacing=100)
        s.text(x + 1.08, top + .33, cw - 1.18, .52, key, 24, d.PURPLE, True, "l", spacing=100)
        s.text(x + .18, top + .98, cw - .30, .30, sub, 13, "62616A", False, "l", spacing=105)
        s.rect(x + .18, top + 1.38, cw - .36, .015, LINE)
        for j, t in enumerate(pts):
            s.rect(x + .20, top + 1.70 + j * .55, .09, .09, d.PURPLE, geom="ellipse")
            s.text(x + .38, top + 1.56 + j * .55, cw - .46, .38, t, 15, d.DARK, False, "l", spacing=105)
        s.rect(x + .01, top + ch - .92, cw - .02, .91, d.PALE)
        s.text(x + .18, top + ch - .84, 1.2, .28, "現況", 11, d.PURPLE, True, "l", spacing=100)
        s.text(x + .18, top + ch - .54, cw - .30, .36, now, 14, d.DARK, False, "l", spacing=100)
    return s, dirp


def page37_three():
    """未來工作三方向版（12/12）：照論文 5.2 改成三張卡片，實機部署排第一（5.2 導言：以實機移轉為首要目標）。
    01＝5.2.1 實機部署、模型辨識與即時控制（併入舊精簡版的 01 控制與 04 部署實機）；
    02＝5.2.2 真實抓持與接觸（手臂避障也在 5.2.2，對應 未來工作.md 第二部分；三維光達口頭補充）；
    03＝5.2.3 視覺感知與任務泛化。現況帶各寫兩行。"""
    dirp = HERE / "第37頁"
    s = frame("未來工作", 4, 37)
    LIGHT, LINE = "D9C2DC", "E2D3E5"
    s.rect(.75, 1.45, 2.55, .48, d.PALE, LINE, 1.0, geom="roundRect")
    s.text(.75, 1.45, 2.55, .48, "本研究｜模擬住宅", 15, d.PURPLE, True, "ctr", "ctr", spacing=100)
    s.rect(3.45, 1.55, .80, .28, LIGHT, geom="rightArrow")
    s.rect(4.40, 1.45, 2.40, .48, d.PURPLE, geom="roundRect")
    s.text(4.40, 1.45, 2.40, .48, "實際住宅環境", 15, d.WHITE, True, "ctr", "ctr", spacing=100)
    s.text(7.00, 1.49, 5.6, .40, "以實機移轉為首要目標，沿用同一控制架構", 14, "62616A", False, "l", "ctr", spacing=100)
    cards = [("01", "部署實機", "實機部署、模型辨識與即時控制",
              ["重新辨識設定點追蹤與延遲", "控制更新在 50 ms 內", "輪式里程與實體光達、相機"],
              "只在模擬中驗證\n開門更新 p95 為 54.9 ms"),
             ("02", "抓持與接觸", "真實抓持、接觸動態與手臂避障",
              ["摩擦、滑移與接觸力", "門與抽屜柔順控制", "手臂與持物納入避障限制"],
              "抓持後以固定連接持物\n避障限制只作用於底盤"),
             ("03", "感知與泛化", "視覺感知與任務泛化",
              ["實體 RGB-D 影像與標定誤差", "線上估測門與抽屜機構", "更多格局與行人互動"],
              "分割只用模擬影像訓練\n機構與物件尺寸為既定先驗")]
    x0, gap, cw, top, ch, band = .75, .35, 3.70, 2.30, 4.30, 1.15
    for k, (num, key, sub, pts, now) in enumerate(cards):
        x = x0 + k * (cw + gap)
        first = k == 0                                                  # 實機部署＝首要目標：紫色外框強調
        s.rect(x, top, cw, ch, d.WHITE, d.PURPLE if first else LINE, 2.0 if first else 1.0)
        s.rect(x, top, cw, .09, d.PURPLE)
        s.text(x + .18, top + .25, 1.0, .66, num, 32, LIGHT, True, "l", spacing=100)
        s.text(x + 1.08, top + .33, cw - 1.18, .52, key, 24, d.PURPLE, True, "l", spacing=100)
        s.text(x + .18, top + .98, cw - .30, .30, sub, 13, "62616A", False, "l", spacing=105)
        s.rect(x + .18, top + 1.38, cw - .36, .015, LINE)
        for j, t in enumerate(pts):
            s.rect(x + .20, top + 1.70 + j * .55, .09, .09, d.PURPLE, geom="ellipse")
            s.text(x + .38, top + 1.56 + j * .55, cw - .46, .38, t, 15, d.DARK, False, "l", spacing=105)
        s.rect(x + .01, top + ch - band, cw - .02, band - .01, d.PALE)
        s.text(x + .18, top + ch - band + .08, 1.2, .28, "現況", 11, d.PURPLE, True, "l", spacing=100)
        s.text(x + .18, top + ch - band + .38, cw - .30, .70, now, 14, d.DARK, False, "l", spacing=115)
    return s, dirp


def page37_extend():
    """未來工作延伸版（12/12 Howard「我想要未來工作就是提到學習式分工跟3d lidar的內容」）。
    內容取自 ~/masterthesis/未來工作.md 第一、二部分（論文 5.2 未寫學習式分工；手臂避障 5.2.2 有寫）。
    兩張卡片：01 學習式底盤與手臂分工、02 三維光達與手臂動態避障；底部一行說明 02 是 01 談整機安全的前置條件。
    三維光達型號與安裝位置未定，只寫「高於手臂」。"""
    dirp = HERE / "第37頁"
    s = frame("未來工作", 4, 37)
    LIGHT, LINE = "D9C2DC", "E2D3E5"
    rich(s, .75, 1.36, 11.8, .45, "在 W-GMPC 全身協同架構上延伸：以【學習】調整底盤與手臂分工，以【三維感測】補上手臂高度的避障。", 16)
    cards = [("01", "學習式分工", "學習式底盤與手臂分工",
              ["學習層（約 2 Hz）調整權重倍率", "依任務階段、目標距離與關節餘裕", "只改正權重：仍為凸 QP、限制不變",
               "對照最佳化後的固定權重"],
              "分工由成本函數的固定權重決定\n接近、拉門、持物都用同一組比例"),
             ("02", "三維光達", "三維光達與手臂動態避障",
              ["加裝三維光達，安裝高度高於手臂", "保留 2D 光達處理近距低矮障礙", "濾除自身手臂點雲並完成外參標定",
               "手臂與持物距離納入 CBF 限制"],
              "2D 光達只掃描離地 0.27 m 的平面\n避障限制只作用於底盤")]
    x0, gap, cw, top, ch, band = .75, .40, 5.70, 2.00, 4.50, 1.00
    for k, (num, key, sub, pts, now) in enumerate(cards):
        x = x0 + k * (cw + gap)
        s.rect(x, top, cw, ch, d.WHITE, LINE, 1.0)
        s.rect(x, top, cw, .09, d.PURPLE)
        s.text(x + .20, top + .22, 1.0, .66, num, 32, LIGHT, True, "l", spacing=100)
        s.text(x + 1.10, top + .30, cw - 1.25, .52, key, 24, d.PURPLE, True, "l", spacing=100)
        s.text(x + .20, top + .90, cw - .35, .30, sub, 13, "62616A", False, "l", spacing=105)
        s.rect(x + .20, top + 1.28, cw - .40, .015, LINE)
        for j, t in enumerate(pts):
            s.rect(x + .22, top + 1.62 + j * .50, .09, .09, d.PURPLE, geom="ellipse")
            s.text(x + .40, top + 1.48 + j * .50, cw - .55, .38, t, 15, d.DARK, False, "l", spacing=105)
        s.rect(x + .01, top + ch - band, cw - .02, band - .01, d.PALE)
        s.text(x + .20, top + ch - band + .07, 1.2, .28, "現況", 11, d.PURPLE, True, "l", spacing=100)
        s.text(x + .20, top + ch - band + .33, cw - .35, .62, now, 14, d.DARK, False, "l", spacing=112)
    s.text(.75, top + ch + .10, 11.8, .34, "02 讓手臂與持物納入避障，是 01 以整機安全為前提調整分工的前置條件",
           13, "62616A", False, "ctr", spacing=100)
    return s, dirp


def page37_all():
    """未來工作整合版（12/12 Howard「還要包含原本的 就是未來工作.md的內容放成一頁」）。
    ~/masterthesis/未來工作.md 三部分放同一頁：上排 01 學習式分工（第一部分）、02 三維光達與手臂避障（第二部分）；
    下排 03–05＝第三部分（論文 5.2.1–5.2.3）。手臂避障只放 02，04 不重複。
    兩排上方各一行說明（延伸方向／實機移轉）；卡片內不放小標（第一版小標擠到下排標題換行）。"""
    dirp = HERE / "第37頁"
    s = frame("未來工作", 4, 37)
    LIGHT, LINE, GREY = "D9C2DC", "E2D3E5", "62616A"

    def card(x, y, w, h, num, key, pts, now, band, psize, step):
        s.rect(x, y, w, h, d.WHITE, LINE, 1.0)
        s.rect(x, y, w, .07, d.PURPLE)
        s.text(x + .16, y + .12, .70, .46, num, 22, LIGHT, True, "l", spacing=100)
        s.text(x + .74, y + .15, w - .90, .40, key, 18, d.PURPLE, True, "l", spacing=100)
        s.rect(x + .16, y + .60, w - .32, .015, LINE)
        for j, t in enumerate(pts):
            s.rect(x + .20, y + .83 + j * step, .08, .08, d.PURPLE, geom="ellipse")
            s.text(x + .36, y + .68 + j * step, w - .48, .36, t, psize, d.DARK, False, "l", spacing=105)
        s.rect(x + .01, y + h - band, w - .02, band - .01, d.PALE)
        s.text(x + .16, y + h - band + .08, .55, .26, "現況", 11, d.PURPLE, True, "l", spacing=100)
        s.text(x + .70, y + h - band + .05, w - .82, band - .10, now, 13, d.DARK, False, "l", spacing=112)

    def caption_row(y, head, rest):
        s.text(.75, y, 1.30, .30, head, 14, d.PURPLE, True, "l", spacing=100)
        s.text(2.00, y + .01, 10.5, .30, rest, 13, GREY, False, "l", spacing=100)

    top = [("01", "學習式底盤與手臂分工",
            ["學習層（約 2 Hz）依任務情境調整權重倍率", "只調權重，限制條件不變", "對照固定權重與最佳化後的固定權重"],
            "分工由固定權重決定，接近、拉門、持物都用同一組比例"),
           ("02", "三維光達與手臂動態避障",
            ["加裝三維光達，安裝高度高於手臂", "保留 2D 光達處理近距低矮障礙", "手臂與持物到障礙的距離納入 CBF 限制"],
            "2D 光達只掃描離地 0.27 m 的平面，避障只約束底盤")]
    bottom = [("03", "實機部署與即時控制",
               ["實機重新辨識設定點追蹤與延遲", "完整控制更新在 50 ms 內", "輪式里程與實體光達、相機"],
               "只在模擬中驗證\n開門更新 p95 為 54.9 ms"),
              ("04", "真實抓持與接觸",
               ["摩擦、接觸位置與相對滑移", "以夾爪位置與接觸力判定抓持", "門與抽屜加入力或柔順控制"],
               "抓持後以固定連接持物\n門與抽屜以位置追蹤操作"),
              ("05", "視覺感知與任務泛化",
               ["實體 RGB-D 影像與標定誤差", "不確定性傳到選位與接近參考", "線上機構估測、更多格局與行人"],
               "分割只用模擬影像訓練\n機構與物件尺寸為既定先驗")]
    x0, W = .75, 11.8
    caption_row(1.30, "延伸方向", "在 W-GMPC 全身協同架構上，以學習調整分工、以三維感測補上手臂高度的避障")
    gap = .35
    w2 = (W - gap) / 2
    for k, c in enumerate(top):
        card(x0 + k * (w2 + gap), 1.64, w2, 2.22, *c, band=.40, psize=15, step=.37)
    caption_row(3.98, "實機移轉", "論文第 5.2 節：以實機移轉為首要目標")
    gap3 = .30
    w3 = (W - 2 * gap3) / 3
    for k, c in enumerate(bottom):
        card(x0 + k * (w3 + gap3), 4.32, w3, 2.42, *c, band=.64, psize=14, step=.37)
    s.text(x0, 6.82, W, .30, "02 讓手臂與持物納入避障，也是 01 以整機安全為前提調整分工的前置條件",
           12, GREY, False, "ctr", spacing=100)
    return s, dirp


def backup5():
    """備用頁 5（12/12 重做）：學習式底盤與手臂分工。論文沒有寫（Howard：不改論文內容），只在問答被問到後續方向時用。
    Howard「學習式分工那一頁做的不怎麼樣」「不要寫後續延伸」⇒ 標題去掉前綴；左改成分工俯視示意（產生分工示意圖.py）
    ＋各階段希望的分工，右為精簡分層流程＋兩個重點。舊版在 備用5_學習式分工/舊版/（"備用5舊版"）。"""
    dirp = HERE / "備用5_學習式分工"
    dirp.mkdir(exist_ok=True)
    s = frame("學習式底盤與手臂分工", 4, "備用 5")
    LINE = "E2D3E5"
    rich(s, .65, 1.38, 12.0, .62,
         "　　底盤與手臂誰多動，目前由成本函數的【固定權重】決定，每個任務階段都用同一組比例；"
         "後續加一層學習，依情境調整權重，命令仍由 W-GMPC 求解。", 16)
    # 左上：分工示意圖
    lx, lw = .70, 6.00
    y = fig(s, dirp / "左_分工示意.png", lx, 2.30, lw, "以移動中抓取為例的兩種分工（俯視示意）")
    # 左下：各階段希望的分工
    y += .12
    s.text(lx + .10, y, lw, .34, "各階段希望的分工不同", 15, d.PURPLE, True, "l", spacing=100)
    y += .42
    rows = [("移動中抓取", "底盤維持前進，手臂多動"),
            ("開門、開抽屜", "底盤跟著門弧與抽屜方向，手臂保留姿勢餘裕"),
            ("持物穿越門口", "手臂收緊，底盤主導")]
    for k, (a, b) in enumerate(rows):
        s.rect(lx + .10, y, lw - .10, .40, d.PALE if k % 2 == 0 else d.WHITE, None, .5)
        s.text(lx + .25, y, 1.75, .40, a, 14, d.PURPLE, True, "l", "ctr", spacing=100)
        s.text(lx + 2.00, y, lw - 2.0, .40, b, 14, d.DARK, False, "l", "ctr", spacing=100)
        y += .40
    # 右：分層流程
    rx, rw = 7.05, 5.55
    cx = rx + rw / 2
    s.rect(rx, 2.30, rw, .80, d.PALE, LINE, 1.0, geom="roundRect")
    s.text(rx, 2.34, rw, .36, "情境", 15, d.PURPLE, True, "ctr", spacing=100)
    s.text(rx, 2.70, rw, .34, "任務階段、目標距離、關節餘裕、障礙距離、是否持物", 14, d.DARK, False, "ctr", spacing=100)
    down(s, cx, 3.18)
    s.rect(rx, 3.42, rw, .80, d.WHITE, d.PURPLE, 1.5, geom="roundRect")
    s.text(rx, 3.45, rw, .40, "學習式分工層（約 2 Hz）", 17, d.PURPLE, True, "ctr", spacing=100)
    s.text(rx, 3.83, rw, .34, "調整底盤追蹤、命令成本比、構型引導的權重倍率", 14, d.DARK, False, "ctr", spacing=100)
    down(s, cx, 4.30)
    s.rect(rx, 4.54, rw, .80, d.PURPLE, None, 1.0, geom="roundRect")
    s.text(rx, 4.57, rw, .40, "W-GMPC（20 Hz）", 17, d.WHITE, True, "ctr", spacing=100)
    s.text(rx, 4.95, rw, .34, "關節、輪級、CBF 限制不變 → 底盤與手臂命令", 14, d.WHITE, False, "ctr", spacing=100)
    # 右下：兩個重點
    ky = 5.60
    s.rect(rx, ky, rw, 1.08, d.PALE, LINE, 1.0)
    rich(s, rx + .25, ky + .12, rw - .40, .40, "只調權重、限制條件不變：最壞只是分工不佳", 14, spacing=118)
    rich(s, rx + .25, ky + .56, rw - .40, .40, "對照【最佳化後的固定權重】，證明價值在依情境切換", 14, spacing=118)
    return s, dirp


def backup5_v1():
    """備用頁 5 第一版（12/12）：左分層架構、右三段文字。Howard 嫌做得不好，已由 backup5 取代。"""
    dirp = HERE / "備用5_學習式分工"
    s = frame("後續延伸｜學習式底盤與手臂分工", 4, "備用 5")
    LINE = "E2D3E5"
    rich(s, .65, 1.38, 12.0, .62,
         "　　目前底盤與手臂的分工由成本函數的【固定權重】隱含決定，接近、拉門、持物與穿越狹窄處都用同一組比例；"
         "後續以學習層依情境調整權重，命令仍由 W-GMPC 求解。", 16)
    # 左：分層架構（原生圖形）
    lx, lw = .75, 5.55
    s.rect(lx, 2.30, lw, .95, "F3EEF7", "DCCFE8", .8)
    s.text(lx + .15, 2.33, lw - .30, .36, "狀態", 14, d.PURPLE, True, "l", spacing=100)
    s.text(lx + .15, 2.66, lw - .30, .55, "任務階段、目標距離、末端誤差、\n關節餘裕、最近障礙距離、是否持物",
           14, d.DARK, False, "l", spacing=110)
    down(s, lx + lw / 2, 3.33)
    s.rect(lx, 3.57, lw, .80, d.WHITE, d.PURPLE, 1.5, geom="roundRect")
    s.text(lx, 3.60, lw, .40, "學習式分工層（約 2 Hz）", 17, d.PURPLE, True, "ctr", spacing=100)
    s.text(lx, 3.98, lw, .34, "輸出：有界正權重倍率（0.25–4 倍）", 14, d.DARK, False, "ctr", spacing=100)
    down(s, lx + lw / 2, 4.45)
    s.rect(lx, 4.69, lw, .80, d.PURPLE, None, 1.0, geom="roundRect")
    s.text(lx, 4.72, lw, .40, "W-GMPC（20 Hz）", 17, d.WHITE, True, "ctr", spacing=100)
    s.text(lx, 5.10, lw, .34, "凸 QP；關節、輪級、CBF 限制不變", 14, d.WHITE, False, "ctr", spacing=100)
    down(s, lx + lw / 2, 5.57)
    s.rect(lx, 5.81, lw, .55, d.PALE, LINE, 1.0, geom="roundRect")
    s.text(lx, 5.81, lw, .55, "原始雷射防護 → 底盤與手臂命令", 15, d.DARK, False, "ctr", "ctr", spacing=100)
    # 右：三段說明
    rx, rw = 6.75, 5.85
    blocks = [("調整的權重", "底盤追蹤、底盤與手臂命令成本比、構型引導；\n可選：移動中操作的伸手起始距離"),
              ("限制條件不變", "只改正權重，每次仍為【凸 QP】、可行集合不變；\n最壞情況是分工不佳，不會使命令越過限制"),
              ("評估方式", "固定權重／【最佳化後的固定權重】／學習式分工；\n比較任務時間、末端誤差、底盤與手臂行程比例、\n命令平順度與最小間距")]
    y = 2.30
    for head, body in blocks:
        n = body.count("\n") + 1
        h = .48 + n * .34
        s.rect(rx, y, rw, h, d.PALE, LINE, 1.0)
        s.text(rx + .25, y + .07, rw - .40, .34, head, 15, d.PURPLE, True, "l", spacing=100)
        rich(s, rx + .25, y + .42, rw - .40, n * .34, body, 14, spacing=118)
        y += h + .18
    s.text(rx, y + .02, rw, .60, "前置條件：手臂與持物先納入動態避障限制（三維光達）",
           13, "62616A", False, "l", spacing=110)
    return s, dirp


def backup6():
    """備用頁 6（12/12）：三維光達與手臂動態避障。論文沒有寫，只在問答被問到後續方向時用。
    內容取自 ~/masterthesis/未來工作.md 第二部分（12/12 決定：2D 與三維光達先兩顆都留）。
    左：側視示意（備用6_三維光達與手臂避障/產生側視示意圖.py）；右：兩顆分工、手臂納入避障、安裝注意。"""
    dirp = HERE / "備用6_三維光達與手臂避障"
    dirp.mkdir(exist_ok=True)
    s = frame("三維光達與手臂動態避障", 4, "備用 6")
    LINE = "E2D3E5"
    rich(s, .65, 1.38, 12.0, .62,
         "　　目前動態避障只用離地約 0.27 m 的【2D 掃描面】，CBF 只約束底盤；手臂伸展時，桌緣、懸空物與行人上半身不在掃描面上。"
         "後續加裝三維光達，讓手臂與持物也納入避障限制。", 16)
    # 右：三段說明
    rx, rw = 6.75, 5.85
    blocks = [("兩顆分工（先兩顆都留）", "2D：近距低矮障礙、原始雷射防護、定位，沿用已驗證設定\n三維：桌緣、懸空物、行人上半身等手臂高度的障礙"),
              ("手臂納入避障", "手臂連桿、夾爪與持物到障礙的距離局部線性化，\n作為【CBF 限制】與底盤放在同一個 QP"),
              ("安裝注意", "依關節角濾除自身手臂的點雲；立柱納入碰撞模型；\n立柱剛性與晃動；時間同步與外參標定")]
    y = 2.30
    for head, body in blocks:
        n = body.count("\n") + 1
        h = .48 + n * .34
        s.rect(rx, y, rw, h, d.PALE, LINE, 1.0)
        s.text(rx + .25, y + .07, rw - .40, .34, head, 15, d.PURPLE, True, "l", spacing=100)
        rich(s, rx + .25, y + .42, rw - .40, n * .34, body, 14, spacing=118)
        y += h + .18
    s.text(rx, y + .02, rw, .60, "也是學習式分工（備用 5）的前置條件",
           13, "62616A", False, "l", spacing=110)
    # 左：側視示意，與右欄垂直置中
    lw = 5.80
    from PIL import Image
    wpx, hpx = Image.open(dirp / "左_側視示意.png").size
    fh = lw * hpx / wpx
    fy = 2.30 + max(0, (y - .18 - 2.30) - (fh + .34)) / 2
    fig(s, dirp / "左_側視示意.png", .70, fy, lw, "側視示意（高度依模擬模型；三維光達位置為建議）")
    return s, dirp


def backup5_merged():
    """備用頁 5（12/12 合併版）：Howard「分工跟 3d lidar 合成一頁」⇒ 原備用 5（學習式分工）與備用 6（三維光達）合成一頁。
    版面比照第 37 頁整合版卡片：左 01 學習式分工（俯視分工示意）、右 02 三維光達與手臂避障（側視示意），
    卡內：圖＋圖說＋三點＋現況帶；底部灰字前置條件。不寫「凸 QP」（Howard：不用特別強調）。
    單頁版保留：\"備用5分工單頁\"（備用5_學習式分工/）、\"備用6單頁\"（備用6_三維光達與手臂避障/）。"""
    dirp = HERE / "備用5_分工與三維光達"
    dirp.mkdir(exist_ok=True)
    s = frame("學習式分工與三維光達避障", 4, "備用 5")
    LIGHT, LINE, GREY = "D9C2DC", "E2D3E5", "62616A"
    cards = [("01", "學習式底盤與手臂分工", HERE / "備用5_學習式分工" / "左_分工示意.png",
              "以移動中抓取為例（俯視示意）",
              ["學習層（約 2 Hz）依任務階段調整權重倍率", "只調權重，限制條件不變", "對照最佳化後的固定權重"],
              "分工由固定權重決定，各階段都用同一組比例"),
             ("02", "三維光達與手臂動態避障", HERE / "備用6_三維光達與手臂避障" / "左_側視示意.png",
              "側視示意（高度依模擬模型；三維光達位置為建議）",
              ["加裝三維光達於車尾立柱，保留 2D 光達", "手臂與持物到障礙的距離納入 CBF 限制", "濾除自身手臂點雲，立柱納入碰撞模型"],
              "2D 光達只掃描離地 0.27 m 的平面，避障只約束底盤")]
    from PIL import Image
    x0, W, gap = .75, 11.8, .35
    w2 = (W - gap) / 2
    y0, fw = 1.35, 5.20
    hs = []
    for c in cards:
        wpx, hpx = Image.open(c[2]).size
        hs.append(fw * hpx / wpx)
    fh = max(hs)
    step, band = .38, .44
    h = .70 + fh + .36 + .12 + 3 * step + .10 + band
    for k, (num, key, img, cap, pts, now) in enumerate(cards):
        x = x0 + k * (w2 + gap)
        s.rect(x, y0, w2, h, d.WHITE, LINE, 1.0)
        s.rect(x, y0, w2, .07, d.PURPLE)
        s.text(x + .16, y0 + .12, .70, .46, num, 22, LIGHT, True, "l", spacing=100)
        s.text(x + .74, y0 + .15, w2 - .90, .40, key, 18, d.PURPLE, True, "l", spacing=100)
        s.rect(x + .16, y0 + .60, w2 - .32, .015, LINE)
        fx = x + (w2 - fw) / 2
        fy = y0 + .70 + (fh - hs[k]) / 2
        s.picture(img, fx, fy, fw, hs[k])
        caption(s, x, y0 + .70 + fh + .04, w2, cap)
        py = y0 + .70 + fh + .48
        for j, t in enumerate(pts):
            s.rect(x + .20, py + .15 + j * step, .08, .08, d.PURPLE, geom="ellipse")
            s.text(x + .36, py + j * step, w2 - .48, .36, t, 15, d.DARK, False, "l", spacing=105)
        s.rect(x + .01, y0 + h - band, w2 - .02, band - .01, d.PALE)
        s.text(x + .16, y0 + h - band + .09, .55, .26, "現況", 11, d.PURPLE, True, "l", spacing=100)
        s.text(x + .70, y0 + h - band + .05, w2 - .82, band - .10, now, 13, d.DARK, False, "l", "ctr", spacing=105)
    s.text(x0, y0 + h + .10, W, .30, "02 讓手臂與持物納入避障，也是 01 以整機安全為前提調整分工的前置條件",
           12, GREY, False, "ctr", spacing=100)
    return s, dirp


def backup5_detail():
    """備用頁 5（12/12 詳細版）：Howard「可以寫更詳細小字」⇒ 合併頁改兩列：每列左圖、右邊小字（11.5 pt）逐項說明。
    01 學習式分工（俯視分工示意）／02 三維光達與手臂避障（側視示意）。內容取自 ~/masterthesis/未來工作.md 第一、二部分。
    上一版（左右兩卡、三點＋現況）＝ backup5_merged，"備用5卡片版"，預覽在 備用5_分工與三維光達/舊版/。"""
    import math
    from PIL import Image
    dirp = HERE / "備用5_分工與三維光達"
    dirp.mkdir(exist_ok=True)
    s = frame("學習式分工與三維光達避障", 4, "備用 5")
    LIGHT, LINE = "D9C2DC", "E2D3E5"
    FS, LH, IG = 11.5, .20, .10          # 字級、行高（吋）、項目間距

    def units(t):
        return sum(.5 if ord(ch) < 0x2E80 else 1.0 for ch in t)

    rows = [("01", "學習式底盤與手臂分工", HERE / "備用5_學習式分工" / "左_分工示意.png", 4.50, [
                ("現況", "分工由成本函數的固定權重決定，接近、拉門、持物、穿越窄處都用同一組比例"),
                ("做法", "學習層約 2 Hz 依任務階段、目標距離、關節餘裕、障礙距離調整權重倍率；\nW-GMPC 仍以 20 Hz 求解，限制條件不變"),
                ("權重", "底盤追蹤（越大越貼導航路徑）、命令成本比（哪邊貴哪邊少動）、\n構型引導（越大手臂越維持參考姿勢）"),
                ("分工", "移動中抓取：底盤維持前進、手臂多動；開門開抽屜：底盤跟著門弧；\n持物穿門：手臂收緊、底盤主導"),
                ("評估", "輕量模擬分段訓練，再回住宅任務；對照固定權重與最佳化後的固定權重")]),
            ("02", "三維光達與手臂動態避障", HERE / "備用6_三維光達與手臂避障" / "左_側視示意.png", 4.30, [
                ("現況", "2D 光達只掃描離地約 0.27 m 的平面；動態障礙 CBF 只約束底盤，\n手臂只做執行前的幾何檢查"),
                ("安裝", "車尾立柱約 1.1–1.3 m（建議位置，型號未定）：高過手臂，\n水平 360° 幾乎不被遮；車體中央正上方是手臂基座"),
                ("兩顆", "2D：近距低矮障礙、原始雷射防護、定位；\n三維：桌緣、懸空物、行人上半身；高處有近距盲區，所以不取代 2D"),
                ("避障", "手臂、夾爪與持物到障礙的距離局部線性化，作為 CBF 限制與底盤放在同一 QP"),
                ("注意", "濾除自身手臂點雲；立柱納入碰撞模型；立柱剛性；時間同步與外參標定"),
                ("關係", "手臂納入避障後，01 才能以整機安全為前提調整分工")])]
    x0, W, y = .75, 11.8, 1.30
    for num, key, img, fw, items in rows:
        wpx, hpx = Image.open(img).size
        fh = fw * hpx / wpx
        tx = x0 + .15 + fw + .30
        tw = x0 + W - .20 - tx
        lead = .62
        cpl = (tw - lead) / (FS / 72 * 1.0)          # 每行可容納的全形字數
        hs = [sum(max(1, math.ceil(units(seg) / cpl)) for seg in b.split("\n")) * LH for _, b in items]
        text_h = sum(hs) + IG * (len(items) - 1)
        h = max(.55 + fh + .08, .20 + text_h + .14)
        s.rect(x0, y, W, h, d.WHITE, LINE, 1.0)
        s.rect(x0, y, W, .07, d.PURPLE)
        s.text(x0 + .16, y + .12, .70, .46, num, 22, LIGHT, True, "l", spacing=100)
        s.text(x0 + .74, y + .15, fw, .40, key, 18, d.PURPLE, True, "l", spacing=100)
        s.picture(img, x0 + .15, y + .55 + (h - .63 - fh) / 2, fw, fh)
        s.rect(tx - .15, y + .20, .012, h - .34, LINE)
        ty = y + .20 + (h - .34 - text_h) / 2
        for (a, b), hh in zip(items, hs):
            s.text(tx, ty, lead, LH, a, FS, d.PURPLE, True, "l", spacing=100)
            s.text(tx + lead, ty, tw - lead, hh, b, FS, d.DARK, False, "l", spacing=100)
            ty += hh + IG
        y += h + .12
    print("bottom", round(y - .12, 2))
    return s, dirp


def page17_mpc():
    """12/16 Howard「17 頁可以提到與 MPC 的差別，不然太多公式很難講」：公式只留誤差定義與離散誤差模型兩條，
    右側沿用論文圖 3.1 動畫（轉完疊 MPC／GMPC 對照），下方加傳統 MPC 與 GMPC 三列對照表。"""
    dirp = HERE / "第17頁"
    s = frame("底盤幾何誤差模型", 2, 17)
    # 12/17 Howard「主要要講到我為何使用 GMPC 而不是 MPC，不要寫什麼重點、什麼下一頁之類的話」
    # ⇒ 左上：兩個理由；右上：論文圖 3.1 動畫；下方：傳統 MPC 與 GMPC 的運動模型／誤差／誤差預測並排
    sub = "5B4A72"
    lx, lw = .60, 5.75
    # 12/17 Howard「最一開始完全沒提到 GMPC」「寫在第 17 不行嘛」⇒ 頁首先交代 GMPC 出處與定義
    rich(s, lx, 1.30, 12.3, .42,
         "本研究底盤追蹤以 Tang 等人提出的【幾何模型預測控制（GMPC）】[11] 為基礎：以 SE(2) 描述底盤位姿，並在其上定義追蹤誤差",
         15)
    s.text(lx, 1.82, lw, .40, "為何底盤採用 GMPC 而非傳統 MPC", 18, INK, True, "l", spacing=110)
    reasons = [("① 轉向時誤差不跳變",
                "傳統 MPC 把角度直接相減，跨 ±π 時誤差跳 2π；\nGMPC 以相對變換取對數，誤差隨實際旋轉連續變化"),
               ("② 誤差模型是線性的",
                "不必對 sin θ、cos θ 反覆線性化，係數只由參考速度決定，\n可與手臂模型合成同一個 QP 一起求解")]
    y = 2.34
    for head, body in reasons:
        s.text(lx, y, lw, .34, head, 16, d.PURPLE, True, "l", spacing=110)
        s.text(lx + .25, y + .36, lw - .25, .66, body, 14, INK, False, "l", spacing=118)
        y += 1.04
    gw = 6.20
    gh = gw * 530 / 1500
    gx, gy = 6.70, 1.86
    s.picture(dirp / "預覽_對照畫面.png", gx, gy, gw, gh)      # 組進簡報時換回原 GIF（同比例）
    caption(s, gx, gy + gh + .02, gw, "旋轉與角度主值表示之比較")
    # ---- 下方並排對照
    x0, ty = .55, 4.46
    cw = [1.55, 5.05, 5.65]
    hh, rh = .36, .66
    for k, (head, w) in enumerate(zip(["比較項目", "傳統 MPC（x、y、θ 當一般向量）", "GMPC（本研究底盤，SE(2)）"], cw)):
        xx = x0 + sum(cw[:k])
        s.rect(xx, ty, w, hh, d.PURPLE, d.WHITE, .65)
        s.text(xx + .08, ty, w - .16, hh, head, 14, d.WHITE, True, "ctr" if k == 0 else "l", valign="ctr", spacing=105)
    rows = [("運動模型", "式4_MPC運動學.png", "x、y、θ 當三個獨立數字", "式6_GMPC運動模型.png", "位姿為剛體變換（位置＋朝向）"),
            ("追蹤誤差", "式5_MPC誤差.png", "角度直接相減，跨 ±π 時跳 2π（右圖黑線）",
             "式2b_幾何追蹤誤差.png", "相對變換取對數，誤差連續（右圖紫線）；δξ 為速度修正量"),
            ("誤差預測", None, "含 sin θ、cos θ，需在每個工作點線性化",
             "式8_GMPC誤差模型.png", "小誤差下為線性，係數只由參考速度決定")]
    y = ty + hh
    for i, (name, f_mpc, n_mpc, f_g, n_g) in enumerate(rows):
        bg = "E5D4E7" if i % 2 == 0 else "F1E9F2"
        for k, w in enumerate(cw):
            s.rect(x0 + sum(cw[:k]), y, w, rh, bg, d.WHITE, .65)
        s.text(x0 + .04, y, cw[0] - .08, rh, name, 14, INK, True, "ctr", valign="ctr", spacing=105)
        for (fp, n, xc) in ((f_mpc, n_mpc, x0 + cw[0]), (f_g, n_g, x0 + cw[0] + cw[1])):
            if fp:
                formula(s, dirp / fp, xc + .12, y + .05, pt=16)
                s.text(xc + .12, y + .38, 5.4, .27, n, 12.5, sub, False, "l", spacing=105)
            else:
                s.text(xc + .12, y, 4.9, rh, n, 14, INK, False, "l", valign="ctr", spacing=105)
        y += rh
    return s, dirp


def page18_merged():
    """12/16 Howard「18 頁沒有寫我的增廣模型」「可以跟第 19 頁合併、不用太多困難的公式」：
    左側三列寫出增廣模型的三個狀態區塊（底盤誤差／設定點／實際關節）與合成式，右側第 19 頁設定點追蹤動畫；
    拿掉逐步合成係數、最小平方辨識等公式，改用文字帶過。
    12/16 晚 Howard「18 頁還是要帶到全身運動學模型」⇒ 左上加回九維構型、末端正向運動學、末端速度（原第 18 頁三式），
    標題改回「全身運動學與增廣模型」，Lite 6 說明移到右側動畫下方。"""
    dirp = HERE / "第18頁_合併版"
    s = frame("全身運動學與增廣模型", 2, 18)
    from PIL import Image
    lx, lw = .55, 6.30
    sub = "5B4A72"
    # 12/17 Howard「做好看一點」⇒ 三色對應右圖（藍＝底盤、紫＝實際關節位置、灰＝設定點），
    # 增廣狀態與控制輸入畫成依維度比例的色塊；預測式放白底框；兩側下方說明各放一張淡色卡片、上下對齊
    C_B, C_Q, C_S = ("DCE6F4", "7F9CC9"), ("E4D7F2", "8E6CC4"), ("ECECEF", "A3A3AD")
    CARD = ("F8F5FB", "DCCFE8")

    def head(n, y, title, note):
        s.rect(lx, y + .03, .32, .32, d.PURPLE, None, 0, geom="ellipse")
        s.text(lx, y + .03, .32, .32, str(n), 14, d.WHITE, True, "ctr", valign="ctr", margin=0)
        s.text(lx + .42, y, 2.2, .38, title, 17, INK, True, "l", valign="ctr", margin=0)
        s.text(lx + .42 + .245 * len(title) + .12, y + .02, 4.0, .36, note, 13, sub, False, "l", valign="ctr", margin=0)

    def pic(png, x, y, pt):
        w, h = Image.open(png).size
        k = pt / 34 / 300
        s.picture(png, x, y, w * k, h * k)
        return w * k, h * k

    def blocks(x0, y, unit, h, items):
        x = x0
        for dim, col, sym, name in items:
            w = dim * unit - .05
            s.rect(x, y, w, h, col[0], col[1], 1.0, geom="roundRect")
            pw, ph = Image.open(dirp / sym).size
            k = 15 / 34 / 300
            s.picture(dirp / sym, x + (w - pw * k) / 2, y + .07, pw * k, ph * k)
            s.text(x, y + h - .28, w, .24, name, 11, INK, False, "ctr", valign="ctr", margin=0)
            x += dim * unit

    # ① 全身構型
    head(1, 1.36, "全身構型", "底盤＋手臂共同決定末端")
    s.rect(lx, 1.80, lw, .62, CARD[0], CARD[1], .8, geom="roundRect")
    pic(HERE / "第18頁" / "式1_全身構型.png", lx + .22, 1.80 + (.62 - .35) / 2, 19)
    for x, w, col, t in ((lx + 3.40, 1.22, C_B, "底盤位姿 3 維"), (lx + 4.70, 1.22, C_Q, "手臂關節 6 維")):
        s.rect(x, 1.94, w, .34, col[0], col[1], .8, geom="roundRect")
        s.text(x, 1.94, w, .34, t, 11.5, INK, False, "ctr", valign="ctr", margin=0)

    # ② 增廣預測模型
    head(2, 2.60, "增廣預測模型", "線性，可直接放進 QP")
    s.rect(lx, 3.04, lw, 2.48, CARD[0], CARD[1], .8, geom="roundRect")
    bx, unit, bh = lx + 1.15, 4.98 / 15, .62
    pic(dirp / "符號_zeta.png", lx + .18, 3.14 + (bh - .27) / 2, 17)
    blocks(bx, 3.14, unit, bh, [(3, C_B, "符號_eB.png", "底盤誤差 (3)"),
                                (6, C_Q, "符號_qa.png", "實際關節位置 (6)"),
                                (6, C_S, "符號_sa.png", "關節設定點 (6)")])
    pic(dirp / "符號_u.png", lx + .18, 3.86 + (bh - .26) / 2, 17)
    blocks(bx, 3.86, unit, bh, [(3, C_B, "符號_dxi.png", "速度修正 (3)"),
                                (6, C_S, "符號_ua.png", "設定點變化率 (6)")])
    s.rect(lx + .18, 4.62, lw - .36, .78, d.WHITE, "B9A3D6", 1.0, geom="roundRect")
    fw, _ = Image.open(dirp / "式9_增廣預測式.png").size
    pic(dirp / "式9_增廣預測式.png", lx + (lw - fw * 21 / 34 / 300) / 2, 4.68, 21)
    s.text(lx + .18, 5.04, lw - .36, .30, "底盤：小誤差模型　｜　手臂：設定點積分＋逐軸一階追蹤（α）", 12, sub, False, "ctr",
           valign="ctr", margin=0)

    # ---- 右：設定點追蹤動畫
    gw = 6.00
    gh = gw * 961 / 1500
    gx, gy = 7.00, 1.36
    s.picture(HERE / "第19頁/右_設定點追蹤響應_動畫_第一格.png", gx, gy, gw, gh)   # 組進簡報時換回原 GIF
    caption(s, gx, gy + gh + .02, gw, "設定點與實際關節位置之追蹤關係")

    # ---- 下方兩張說明卡片（左右對齊）
    cy, ch = 5.72, 1.14
    s.rect(lx, cy, lw, ch, CARD[0], CARD[1], .8, geom="roundRect")
    rich(s, lx + .18, cy, lw - .30, ch,
         "末端位姿由預測的底盤位姿與實際關節位置重建，\n底盤與手臂因此經同一個【末端追蹤目標】耦合", 14, spacing=125, valign="ctr")
    s.rect(gx, cy, gw - .05, ch, CARD[0], CARD[1], .8, geom="roundRect")
    rich(s, gx + .18, cy, gw - .35, ch,
         "Lite 6 以位置命令驅動：控制器輸出【設定點變化率】，積分成設定點後由伺服追蹤。"
         "命令停止後關節仍追向設定點，【設定點變化率不等於關節速度】，所以狀態同時保留關節位置與設定點。",
         14, spacing=125, valign="ctr")
    return s, dirp


PAGES = {1: page01, 15: page15, 16: page16, 17: page17, 18: page18, 19: page19, 20: page20,
         "17MPC對照版": page17_mpc, "18合併版": page18_merged,
         21: page21, 22: page22, 23: page23, 24: page24, 25: page25, 26: page26, 27: page27, 28: page28, 29: page29, 30: page30, 31: page31,
         32: page32, 33: page33_two, "33表格版": page33_nocurve, "33曲線圖版": page33, 34: page34, 35: page35, 36: page36, 37: page37_deep, "37精簡版": page37_concise, "37六角形版": page37, "37三方向版": page37_three, "37延伸版": page37_extend, "37整合版": page37_all, "備用5": backup5_detail, "備用5卡片版": backup5_merged, "備用5分工單頁": backup5, "備用5舊版": backup5_v1, "備用6單頁": backup6,
         "備用1": backup1, "備用2": backup2}


def main(n):
    d.SLIDES.clear()
    s, dirp = PAGES[n]()
    tag = f"第{n:02d}頁" if isinstance(n, int) else n
    tmp = Path(tempfile.mkdtemp(prefix="slidepv_", dir="/tmp/claude-1000/s/661634897369/scratchpad"))
    d.OUT = tmp
    d.TOTAL_SLIDES = 1
    d.DEST = tmp / f"預覽_{tag}.pptx"
    real_number = s.number
    s.number = 1                      # 單頁檔案內部編號；頁碼文字已寫成 n/38
    d.write_deck()
    _add_mp4_type(d.DEST)
    s.number = real_number
    subprocess.run(["soffice", "--headless", "--convert-to", "pdf", "--outdir", str(tmp), str(d.DEST)],
                   check=True, capture_output=True, timeout=180)
    pdf = d.DEST.with_suffix(".pdf")
    subprocess.run(["pdftoppm", "-r", "150", "-png", "-singlefile", str(pdf), str(tmp / "pv")], check=True)
    shutil.copy(d.DEST, dirp / d.DEST.name)
    shutil.copy(tmp / "pv.png", dirp / f"預覽_{tag}.png")
    shutil.rmtree(tmp)
    print(dirp / f"預覽_{tag}.png")


if __name__ == "__main__":
    for a in sys.argv[1:]:
        main(int(a) if a.isdigit() else a)
