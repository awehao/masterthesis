#!/usr/bin/env python3
"""Build an editable 30-slide proposal from the supplied Tsai PPTX master.

Only the template's theme, masters, layouts and their dependencies are reused.
All research text, tables, charts, notes and page numbers are new. Research
figures remain unmodified; panel selection uses PowerPoint picture cropping.
"""
from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
import math
import os
import posixpath
import re
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

from lxml import etree as E
from PIL import Image
os.environ.setdefault("MPLCONFIGDIR", "/tmp/proposal_tsai_matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent
ASSETS = OUT / "assets"
ASSETS.mkdir(exist_ok=True)
TEMPLATE = Path("/home/howardchen/下載/proporsal_tsai.pptx")
THESIS = Path("/home/howardchen/下載/thesis__pre_ (15).pdf")
DEST = OUT / "預口試簡報_30頁初稿.pptx"
TOTAL_SLIDES = 30
EDITION_LABEL = "30 頁初稿"
C2 = ROOT / "預口試論文/overleaf/figsrc/ch02"
C3 = ROOT / "預口試論文/第三章_精簡重整版/figsrc/ch03"
C4 = ROOT / "預口試論文/第四章_最新實驗重整版/figsrc/ch04"

NS = {
    "p": "http://schemas.openxmlformats.org/presentationml/2006/main",
    "a": "http://schemas.openxmlformats.org/drawingml/2006/main",
    "r": "http://schemas.openxmlformats.org/officeDocument/2006/relationships",
}
REL = "http://schemas.openxmlformats.org/package/2006/relationships"
CT = "http://schemas.openxmlformats.org/package/2006/content-types"
EMU = 914400
W, H = 13.3333333333, 7.5
PURPLE, PALE, GRAY = "840684", "F3E8F3", "8B8B8B"
DARK, SOFT, WHITE, BLUE, GOLD = "202124", "62616A", "FFFFFF", "315B75", "B17C24"
FONT = "微軟正黑體"
SLIDES = []
MEDIA = {}
MEDIA_MANIFEST = []
FORMULAS = {}
ORIGINAL = {}


def el(tag, parent=None, **attrs):
    prefix, local = tag.split(":")
    node = E.Element(f"{{{NS[prefix]}}}{local}", **{k: str(v) for k, v in attrs.items()})
    if parent is not None:
        parent.append(node)
    return node


def xml(root):
    return E.tostring(root, encoding="UTF-8", xml_declaration=True, standalone=True)


def inch(v):
    return str(round(v * EMU))


def fill(parent, color):
    if color is None:
        el("a:noFill", parent)
    else:
        el("a:srgbClr", el("a:solidFill", parent), val=color)


def xfrm(parent, x, y, w, h):
    xf = el("a:xfrm", parent)
    el("a:off", xf, x=inch(x), y=inch(y))
    el("a:ext", xf, cx=inch(w), cy=inch(h))


class Slide:
    def __init__(self, title, section=0, layout=1, source="", note="", seconds=50):
        self.number = len(SLIDES) + 1
        self.title, self.section = title, section
        self.source, self.note, self.seconds = source, note, seconds
        self.assets = []
        self.root = E.Element(f"{{{NS['p']}}}sld", nsmap=NS)
        self.cs = el("p:cSld", self.root, name=title)
        self.tree = el("p:spTree", self.cs)
        nv = el("p:nvGrpSpPr", self.tree)
        el("p:cNvPr", nv, id="1", name="")
        el("p:cNvGrpSpPr", nv)
        el("p:nvPr", nv)
        el("p:grpSpPr", self.tree)
        el("a:masterClrMapping", el("p:clrMapOvr", self.root))
        self.rels = [("rId1", "slideLayout", f"../slideLayouts/slideLayout{layout}.xml")]
        self.id = 2
        self.bounds = []
        SLIDES.append(self)
        if layout == 1:
            self.navigation(section)
            self.text(.35, .68, 12.6, .57, title, 29, PURPLE, bold=True)
            if source:
                self.text(.40, 7.15, 11.7, .22, source, 10.5, SOFT)
            self.text(12.15, 7.12, .80, .26, f"{self.number}/{TOTAL_SLIDES}", 11, SOFT, align="r")

    def nv(self, name):
        sp = el("p:sp", self.tree)
        nv = el("p:nvSpPr", sp)
        el("p:cNvPr", nv, id=self.id, name=name)
        self.id += 1
        el("p:cNvSpPr", nv, txBox="1")
        el("p:nvPr", nv)
        return sp

    def rect(self, x, y, w, h, color=WHITE, line=None, line_width=.8, geom="rect"):
        sp = self.nv("色塊")
        pr = el("p:spPr", sp)
        xfrm(pr, x, y, w, h)
        el("a:avLst", el("a:prstGeom", pr, prst=geom))
        fill(pr, color)
        ln = el("a:ln", pr, w=round(line_width * 12700))
        fill(ln, line)
        self.bounds.append((x, y, w, h, "shape"))
        return sp

    def line(self, x, y, w, color=PURPLE, thickness=.018):
        return self.rect(x, y, w, thickness, color)

    def text(self, x, y, w, h, text, size=23, color=DARK, bold=False,
             align="l", valign="t", fillcolor=None, margin=.02, spacing=112):
        sp = self.nv(text[:60])
        pr = el("p:spPr", sp)
        xfrm(pr, x, y, w, h)
        el("a:avLst", el("a:prstGeom", pr, prst="rect"))
        fill(pr, fillcolor)
        fill(el("a:ln", pr), None)
        body = el("p:txBody", sp)
        el("a:bodyPr", body, wrap="square", anchor=valign,
           lIns=inch(margin), rIns=inch(margin), tIns=inch(margin), bIns=inch(margin))
        el("a:lstStyle", body)
        for line in str(text).split("\n"):
            p = el("a:p", body)
            pp = el("a:pPr", p, algn=align)
            el("a:spcPct", el("a:lnSpc", pp), val=round(spacing * 1000))
            el("a:spcPts", el("a:spcAft", pp), val="0")
            run = el("a:r", p)
            rp = el("a:rPr", run, lang="zh-TW", altLang="en-US", sz=round(size * 100), b=int(bold))
            fill(rp, color)
            el("a:latin", rp, typeface=FONT)
            el("a:ea", rp, typeface=FONT)
            el("a:cs", rp, typeface=FONT)
            el("a:t", run).text = line
            el("a:endParaRPr", p, lang="zh-TW", sz=round(size * 100))
        self.bounds.append((x, y, w, h, text[:40]))
        return sp

    def navigation(self, active):
        labels = ["研究背景", "研究系統", "研究方法", "實驗成果", "結論與未來工作"]
        for k, label in enumerate(labels):
            self.text(k * W / 5, 0, W / 5, .54, label, 16.5,
                      WHITE if k == active else SOFT, bold=k == active,
                      align="ctr", valign="ctr", margin=.01,
                      fillcolor=PURPLE if k == active else WHITE)

    def picture(self, path, x, y, w, h, crop=None, alt=""):
        path = Path(path)
        key = str(path.resolve())
        if key not in MEDIA:
            ext = path.suffix.lower()
            name = f"proposal_{len(MEDIA)+1:03}{ext}"
            MEDIA[key] = (name, path.read_bytes())
            MEDIA_MANIFEST.append({"name": name, "source": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
        name = MEDIA[key][0]
        iw, ih = Image.open(path).size
        if crop:
            l, t, r, b = crop
            iw, ih = iw * (r-l), ih * (b-t)
        scale = min(w / iw, h / ih)
        fw, fh = iw * scale, ih * scale
        x, y = x + (w-fw)/2, y + (h-fh)/2
        rid = f"rId{len(self.rels)+1}"
        self.rels.append((rid, "image", "../media/" + name))
        pic = el("p:pic", self.tree)
        nv = el("p:nvPicPr", pic)
        el("p:cNvPr", nv, id=self.id, name=alt or path.stem, descr=alt or path.name)
        self.id += 1
        el("a:picLocks", el("p:cNvPicPr", nv), noChangeAspect="1")
        el("p:nvPr", nv)
        bf = el("p:blipFill", pic)
        el("a:blip", bf, **{f"{{{NS['r']}}}embed": rid})
        if crop:
            el("a:srcRect", bf, l=round(l*100000), t=round(t*100000), r=round((1-r)*100000), b=round((1-b)*100000))
        el("a:fillRect", el("a:stretch", bf))
        pr = el("p:spPr", pic)
        xfrm(pr, x, y, fw, fh)
        el("a:avLst", el("a:prstGeom", pr, prst="rect"))
        self.assets.append(str(path))
        self.bounds.append((x, y, fw, fh, "picture:"+path.name))

    def equation(self, tex, x, y, w, h):
        if tex not in FORMULAS:
            fig = plt.figure(figsize=(10, 1.2))
            fig.text(.01, .5, "$"+tex+"$", fontsize=27, va="center", color="#202124")
            p = ASSETS / f"formula_{len(FORMULAS)+1:02}.png"
            fig.savefig(p, dpi=250, transparent=True, bbox_inches="tight", pad_inches=.09)
            plt.close(fig)
            FORMULAS[tex] = p
        self.picture(FORMULAS[tex], x, y, w, h, alt="公式："+tex)

    def takeaway(self, text):
        self.text(.40, 6.56, 12.50, .43, text, 19.5, PURPLE, bold=True,
                  fillcolor=PALE, margin=.06, valign="ctr")

    def bullets(self, items, x, y, w, step=.80, size=23, color=DARK):
        for k, item in enumerate(items):
            self.text(x, y+k*step, .25, step-.10, "•", size, PURPLE, bold=True)
            self.text(x+.32, y+k*step, w-.32, step-.10, item, size, color)

    def table(self, headers, rows, x, y, widths, row_h=.66, size=20, header_h=.63, aligns=None):
        all_rows = [headers]+rows
        yy = y
        for i, row in enumerate(all_rows):
            xx = x
            rh = header_h if i == 0 else row_h
            for k, (v, cw) in enumerate(zip(row, widths)):
                c = WHITE if i == 0 else DARK
                bg = PURPLE if i == 0 else ("F4F1F5" if i % 2 else WHITE)
                self.rect(xx, yy, cw, rh, bg, "DFD8E0", .5)
                self.text(xx+.07, yy+.04, cw-.14, rh-.08, v, size,
                          c, bold=i == 0, valign="ctr",
                          align=aligns[k] if aligns else ("l" if k == 0 else "ctr"))
                xx += cw
            yy += rh


def divider(num, cn, en, note):
    s = Slide(cn, num-1, 2, note=note, seconds=10)
    s.text(1.20, 2.85, 8.60, .90, cn, 47, WHITE, bold=True)
    s.text(1.18, 3.83, 8.7, .55, en, 23, WHITE)
    s.text(11.10, 3.04, 1.30, .90, f"{num:02}", 59, WHITE, bold=True)
    return s


def label(s, text, x, y, w, size=23):
    s.text(x, y, w, .42, text, size, PURPLE, bold=True)


def bar(s, x, y, w, value, vmax, color=PURPLE, h=.30):
    s.rect(x, y, w, h, "F0EDF1")
    if value > 0:
        s.rect(x, y, w*value/vmax, h, color)


def build_content():
    s = Slide("動態環境下移動機械臂之幾何預測導航與全身協同操作", layout=3, seconds=25,
              note="先以一句話說明研究：在底盤與手臂持續運動時，以共同預測模型協調導航、接近與機構操作。這是一份依最新版論文完成的預口試報告，並非實機成果報告。封面月份沿用論文；確定口試日期後可再更換。")
    s.rect(.18, .13, .53, .53, PURPLE)
    s.text(.81, .20, 5.8, .40, "碩士論文計畫書預口試", 21, DARK, bold=True)
    s.line(.18, .79, 12.95, PURPLE, .012)
    s.text(.65, 1.64, 12.05, 1.30, "動態環境下移動機械臂之\n幾何預測導航與全身協同操作", 37, DARK, bold=True, align="ctr")
    s.text(.72, 3.05, 11.9, .84, "Geometric Model Predictive Control for Navigation and\nWhole-Body Manipulation of Mobile Manipulators in Dynamic Environments", 19.5, DARK, align="ctr")
    s.rect(1.75, 4.18, 9.82, 2.10, "E4D2E5")
    s.rect(1.75, 4.18, .07, 2.10, PURPLE)
    s.text(2.05, 4.38, 9.2, 1.78,
           "報告者：陳文顥\n指導教授：陳榮順 教授\n國立清華大學 動力機械工程學系\n2026 年 12 月", 21, DARK, spacing=110)

    s = Slide("簡報架構", layout=4, seconds=25,
              note="簡報依研究背景、系統、方法、實驗和結論五部分進行。主要時間放在命令介面相容的模型，以及導航與住宅任務的證據。", source="")
    s.text(.42, .40, 5, .75, "目錄", 44, PURPLE, bold=True)
    s.text(1.95, .75, 4, .50, "CONTENTS", 27, "D9C5DB", bold=True)
    s.rect(0, 2.38, W, 5.12, PURPLE)
    items = [("01", "研究背景", "研究問題\n相關研究\n研究目標", "3–6"),
             ("02", "研究系統", "移動機械臂\n控制架構", "7–9"),
             ("03", "研究方法", "增廣模型\n預測控制\n導航與操作", "10–17"),
             ("04", "實驗成果", "模型驗證\n導航比較\n住宅整合", "18–28"),
             ("05", "結論", "成果與限制\n未來工作", "29–30")]
    for k, (n, t, body, pages) in enumerate(items):
        x=.43+k*2.51
        s.rect(x, 2.77, 2.27, 3.80, WHITE, "D9B9D9", 1)
        s.text(x+.10, 3.02, 2.07, .54, n, 30, PURPLE, True, "ctr")
        s.text(x+.08, 3.70, 2.11, .55, t, 26, PURPLE, True, "ctr")
        s.text(x+.23, 4.45, 1.85, 1.35, body, 22, spacing=135)
        s.text(x+.23, 6.02, 1.85, .30, pages+" 頁", 15, SOFT, align="ctr")

    divider(1, "研究背景", "Research Background", "從實際住宅任務的連續性切入，不逐頁重述論文前言。")

    s = Slide("研究問題：導航與操作必須共同安排", 0, source="論文第 1.2 節；第 4.4–4.5 節", seconds=55,
              note="底盤為避障改變速度與位置時，操作目標相對機器人的位置也改變。手臂可達性與機構幾何又限制底盤怎麼走。研究問題因此同時涉及交會時間、可達範圍和命令執行差異。圖片為論文代表流程的模擬重建，不是實機照片。")
    for k, (crop, cap) in enumerate([((0,0,.50,.333),"開門與通行"),((.50,0,1,.333),"移動中抓取"),((0,.333,.50,.667),"抽屜機構操作")]):
        x=.45+k*4.19
        s.picture(C4/"task_process_snapshots.png", x, 1.45, 4.05, 2.43, crop=crop)
        s.text(x, 3.92, 4.05, .43, cap, 24, PURPLE, True, "ctr")
    s.bullets(["避障改變底盤運動，也改變末端與物件的相對位置。",
               "手臂可達範圍與門、抽屜幾何，反過來限制底盤運動。"], .62, 4.65, 12.0, step=.71, size=23)
    s.takeaway("核心問題：在運動限制下，協調底盤行進、手臂動作與操作時機。")

    s = Slide("相關研究與本研究切入點", 0, source="論文第 1.3 節；Tang 等（2024）、Haviland 等（2022）、Mittal 等（2022）、Grandia 等（2019）", seconds=65,
              note="這裡不主張相關研究完全未處理這些問題，而是說明本研究採用的方向：以幾何底盤模型為基礎，結合位置命令追蹤模型及共同任務參考。Holistic 是當下誤差驅動的反應式全身 QP，後續比較使用移植配置，並非重現原作平台。")
    s.table(["研究方向", "代表研究", "本研究連結"], [
        ["幾何模型預測控制", "Tang 等（2024）", "底盤幾何追蹤模型"],
        ["反應式全身控制", "Haviland 等（2022）", "底盤與手臂共同分配運動"],
        ["關節式物件操作", "Mittal 等（2022）", "門扇、抽屜機構幾何"],
        ["執行動態建模", "Grandia 等（2019）", "控制命令與實際響應的差異"],
    ], .52, 1.55, [3.5, 3.4, 5.3], row_h=.83, size=21)
    s.text(.65, 5.73, 12.05, .48, "切入點：把幾何預測、手臂位置介面與連續住宅任務放入共同控制架構。", 23, PURPLE, True)

    s = Slide("研究目標與主要貢獻", 0, source="論文第 1.2.3 節；第 5.1 節", seconds=55,
              note="三項貢獻依序對應模型、導航和全身操作。已完成的證據範圍為模擬與離線模型驗證；不可將時間縮短直接等同成功率或真實抓持可靠性提升。")
    blocks=[("01", "命令介面相容的預測模型", "區分實際關節位置與位置設定點，描述手臂持續追蹤與命令延遲。"),
            ("02", "結合障礙預測的導航", "調整未來交會時機，並以控制屏障及掃描防護限制接近速度。"),
            ("03", "共同全身控制與任務銜接", "聯合求解底盤與手臂輸入，串接抓取、收納、門扇及抽屜操作。")]
    for k,(n,t,b) in enumerate(blocks):
        y=1.60+k*1.48
        s.text(.60,y,.80,.66,n,36,PURPLE,True)
        label(s,t,1.62,y,10.8,25)
        s.text(1.62,y+.57,10.65,.74,b,23)

    divider(2,"研究系統","Research System","介紹平台與訊號流，避免報告電腦設備或軟體封包細節。")

    s=Slide("移動機械臂平台與命令介面",1,source="論文第 2.1–2.2 節；表 2.1",seconds=55,
            note="平台為四輪十字配置全向底盤加 Lite 6 六軸手臂與平行夾爪。底盤與手臂介面不同，是後續建模的原因。圖中的本體座標、手臂安裝偏移與 TCP 依論文定義；不在此頁羅列所有硬體規格。")
    s.picture(C2/"robot_coordinate_frames.png",.45,1.45,6.1,4.85)
    s.table(["項目","設定"],[
        ["移動底盤","平面三自由度、全向移動"],
        ["六軸手臂","UFACTORY Lite 6"],
        ["感測來源","雷射、機身與手腕 RGB-D"],
        ["底盤輸入","本體座標速度命令"],
        ["手臂輸入","關節位置設定點"],
    ],6.95,1.66,[1.75,3.9],row_h=.72,size=20)
    s.takeaway("控制器求解底盤速度與手臂設定點變化率，執行端累積手臂位置設定點。")

    s=Slide("導航、感知與全身控制架構",1,source="論文第 2.4 節；圖 2.4",seconds=60,
            note="導航提供路徑，視覺提供操作目標，參考生成依物件幾何及可達性安排底盤與末端目標。全身 QP 同時求解兩者輸入，命令處理後的實際輸入及狀態回授至下一輪。幾何檢查包含執行前的連桿與家具檢查，不能宣稱所有避障條件都已在 QP 中。")
    s.picture(C2/"system_control_architecture.png",.60,1.46,12.1,4.60)
    s.takeaway("共同參考與狀態回授，讓導航、接近、抓持及操作階段連續銜接。")

    divider(3,"研究方法","Research Methodology","先交代狀態與輸入，再說明耦合成本、避障及不同操作參考。")

    s=Slide("全身運動學與增廣狀態",2,source="論文第 3.1–3.2 節",seconds=70,
            note="底盤三自由度加六軸手臂為九維構型。為描述位置命令伺服，預測狀態額外保留六個設定點，得到十五維狀態；控制輸入是三個底盤速度偏差及六個設定點變化率。末端由共同正向運動學重建，因此兩者可經由同一末端目標耦合。")
    label(s,"末端由底盤與手臂構型共同決定",.58,1.47,12)
    s.equation(r"{}^{W}T_E={}^WT_B\,{}^BT_A\,{}^AT_E(q_a)",.78,2.03,11.6,.74)
    s.equation(r"\zeta_{k+1}=F_k\zeta_k+G_ku_k+d_k",.78,3.00,11.6,.62)
    s.line(.58,3.86,12.1,"D5CDD7",.013)
    label(s,"預測狀態：15 維",.65,4.04,5.8)
    label(s,"控制輸入：9 維",7.0,4.04,5.5)
    s.equation(r"\zeta=[e_B^{\top},q_a^{\top},s_a^{\top}]^{\top}",.65,4.62,5.8,.64)
    s.equation(r"u=[\delta\xi^{\top},u_a^{\top}]^{\top}",7.0,4.62,5.5,.64)
    s.text(.68,5.50,5.65,.80,"底盤幾何誤差、實際關節位置、\n關節位置設定點",22)
    s.text(7.03,5.50,5.50,.80,"底盤速度修正量、\n手臂設定點變化率",22)
    s.takeaway("設定點與實際關節位置分別預測，避免把命令變化直接當成關節運動。")

    s=Slide("手臂位置介面：設定點變化率不等於關節速度",2,source="論文第 3.2 節；圖 3.2",seconds=80,
            note="先講圖：虛線設定點固定後，實線實際位置仍持續接近。模型第一式描述一個物理步的追蹤及偏置，第二式才是設定點積分。合成多個物理步，與底盤離散模型組成增廣模型。係數須由時間對齊的實際設定點與關節位置辨識。")
    s.picture(C3/"arm_setpoint_tracking.png",.55,1.48,6.20,3.25)
    s.equation(r"q_a^{j+1}=(I-D_{\alpha})q_a^j+D_{\alpha}s_a^j+b_a",7.02,1.76,5.70,1.05)
    s.equation(r"s_a^{j+1}=s_a^j+\Delta t_p u_a^j",7.02,3.04,5.70,.78)
    s.text(7.12,4.15,5.50,1.40,"追蹤係數描述伺服響應；\n偏置描述持續的追蹤差異。\n兩者由對齊資料辨識。",22)
    s.text(.73,5.17,5.9,.86,"設定點固定時，\n實際關節仍可能繼續移動。",24,PURPLE,True)
    s.takeaway("將物理步模型合成至控制週期，建立與位置命令介面相容的多步預測。")

    s=Slide("共同最佳化目標與運動限制",2,source="論文第 3.3 節；第 3.4.4 節",seconds=85,
            note="末端位姿成本使底盤與手臂出現交叉項，這是共同運動分配的來源。六項成本包括底盤、末端、輸入、差分，以及依階段啟用的構型與鬆弛。QP 內的避障主要為底盤平面屏障，開門配置另加接觸位姿限制；手臂連桿與家具、自碰撞由執行前的預測軌跡檢查處理，並非全部納入 QP。")
    s.equation(r"J=J_B+J_E+J_u+J_{\Delta}+J_{\mathrm{post}}+J_{\varepsilon}",.75,1.45,11.8,.70)
    label(s,"追蹤與命令成本",.65,2.57,5.8)
    s.bullets(["底盤路徑與末端位姿追蹤", "輸入大小與完整命令差分", "選用：構型引導、避障鬆弛"],.65,3.18,5.8,step=.83,size=23)
    label(s,"可執行與幾何限制",7.03,2.57,5.5)
    s.bullets(["實際關節與位置設定點限位", "速度、命令變化與輪級限制", "底盤避障與選用接觸位姿限制"],7.03,3.18,5.5,step=.83,size=23)
    s.equation(r"\min_{\mathbf{U},\varepsilon}\ \frac{1}{2}\mathbf{U}^{\top}H\mathbf{U}+g^{\top}\mathbf{U}+J_{\varepsilon}\quad\mathrm{s.t.}\ A\mathbf{U}+B_{\varepsilon}\varepsilon\leq b,\ \varepsilon\geq0",.75,5.85,11.8,.48)
    s.takeaway("末端追蹤成本耦合底盤與手臂；連桿及家具淨空另由執行前軌跡檢查把關。")

    s=Slide("動態導航：預測交會、調整參考、限制接近",2,source="論文第 3.4 節；圖 3.4",seconds=75,
            note="同一未來時刻比較保持原速度、降速或側移。先預測障礙與機器人的共同時間位置，再選擇調速或偏移；QP 內的控制屏障限制接近速度；原始掃描防護處理追蹤器未涵蓋的近距離回波。這些層次處理不同問題，且局部近似與鬆弛不支持完整無碰撞保證。")
    s.picture(C3/"dynamic_obstacle_prediction.png",.52,1.55,12.25,3.39)
    for k,(a,b) in enumerate([("障礙運動估測","位置與平移速度"),("導航參考調整","調速與側向偏移"),("命令限制與防護","CBF、掃描與輪級限制")]):
        x=.62+k*4.20
        label(s,a,x,5.08,3.9,23)
        s.text(x,5.64,3.9,.55,b,21)
    s.takeaway("以共同時間軸處理未來交會，並保留實際命令層的近距離防護。")

    s=Slide("視覺目標定位與可行操作選位",2,source="論文第 2.4.2、3.5 節；圖 2.6、3.6",seconds=75,
            note="分割前端為 Mask R-CNN ResNet-50-FPN v2，六個前景類別。RGB 推論取得遮罩，深度產生三維點，再用觀測當時的機器人姿態與相機外參轉至世界座標。選位檢查導航可達、手臂構型、淨空與奇異值等條件。測試平均 IoU 0.7642 來自住宅實驗使用的同一模型；僅在模擬資料驗證。")
    label(s,"六類目標遮罩與深度配對",.55,1.48,6.10,23)
    s.picture(C2/"mask_rcnn_class_examples.png",.55,2.08,6.05,4.10)
    label(s,"從目標幾何到可行操作位置",7.0,1.48,5.65,23)
    s.bullets(["以觀測時刻姿態完成座標轉換", "檢查導航可達、關節範圍與淨空", "同步生成底盤與末端接近參考"],7.0,2.16,5.6,step=1.16,size=22)
    s.takeaway("獨立測試集六類平均遮罩 IoU：0.7642；驗證範圍為模擬影像。")

    s=Slide("操作參考：鉸鏈、滑軌與底盤相對持物",2,source="論文第 3.6 節；圖 3.7",seconds=75,
            note="門扇把手繞鉸鏈形成圓弧；抽屜把手沿滑軌平移。抓持成立時以固定相對位姿描述閉鏈，再生成相容的末端參考。門角不是每次 QP 的新增控制變數。持物與收納可改為底盤相對目標，使底盤移動不直接產生同樣的世界固定追蹤誤差。此處尚不包含摩擦與滑移的最佳化。")
    s.picture(C3/"mechanism_operation_topview.png",.65,1.49,12.0,3.30)
    for k,(a,b) in enumerate([("門扇：繞鉸鏈旋轉","由門角更新把手與末端位姿"),("抽屜：沿滑軌平移","依軸向位移更新操作進度"),("持物：底盤相對目標","導航與手臂保持可同步執行")]):
        x=.64+k*4.20
        label(s,a,x,5.03,3.95,22)
        s.text(x,5.59,3.92,.70,b,21)
    s.takeaway("依任務階段切換參考幾何，持續承接實際關節位置、設定點與參考進度。")

    s=Slide("命令延遲與追蹤偏差的預測補償",2,source="論文第 3.7 節；第 4.1.1 節",seconds=75,
            note="新命令作用前機器人仍在運動，因此先以已知命令前推到作用時刻，參考也從同一時刻取用。住宅設定的命令延遲為 0.08 s。模型偏置修正狀態預測，TCP 積分修正操作目標，兩者作用不同，且並非所有階段同時啟用。實際輸入回授使下一輪模型與執行一致。兩種補償的獨立閉迴路效益尚待消融驗證。")
    stages=[("目前狀態","位置、設定點"),("延遲前推","已知作用命令"),("全身 QP","同步參考與限制"),("命令執行","實際輸入回授")]
    for k,(a,b) in enumerate(stages):
        x=.60+k*3.18
        s.rect(x,1.82,2.85,1.43,PALE,"C6AAC9",.9)
        s.text(x+.12,2.02,2.61,.43,a,25,PURPLE,True,"ctr")
        s.text(x+.08,2.62,2.69,.40,b,19,DARK,align="ctr")
        if k<3:s.text(x+2.89,2.25,.27,.45,"→",23,PURPLE,True,"ctr")
    label(s,"模型偏置",.77,3.94,5.5,25)
    s.text(.77,4.57,5.45,1.18,"利用對齊的設定點與關節殘差，\n更新狀態預測中的等效偏移。",23)
    label(s,"有界末端位置積分",7.10,3.94,5.45,25)
    s.text(7.10,4.57,5.45,1.18,"於指定接近末段修正目標位置，\n到位仍依原始操作幾何判定。",23)
    s.takeaway("狀態與參考使用相同命令作用時刻；補償個別效益仍須閉迴路消融驗證。")

    divider(4,"實驗成果","Experimental Results","依模型、導航、操作策略及住宅整合四組證據回答研究問題。")

    s=Slide("實驗設計與共同模擬條件",3,source="論文第 4.1 節；表 4.1–4.2",seconds=75,
            note="模型驗證使用收合、中間、伸展三區。導航以三種布局比較 GMPC、MPPI、DWB、RPP；全身操作在一般與受限空間比較移動中和停車；住宅實驗再加入兩種格局、有無行人及反應式控制。導航前期使用 Gazebo，住宅使用 Isaac Sim；依各實驗的感測與物理碰撞設定解讀。住宅全身控制週期 50 ms、預測二十步對應一秒；雷射為無雜訊、里程來自物理位姿且無輪滑。住宅控制使用物理構型回授，抓持成立後固定連接。")
    s.table(["驗證項目","比較內容","回答問題"],[
        ["手臂模型","三構型、三種預測方式","位置介面模型是否準確？"],
        ["動態導航","三布局、四方法與模組消融","到達、間距與時間如何取捨？"],
        ["操作策略","一般與受限空間","運動重疊能節省多少時間？"],
        ["住宅整合","兩格局、有／無行人、反應式控制","完整流程與操作限制如何？"],
    ],.52,1.50,[2.25,4.60,5.40],row_h=.77,size=20)
    s.text(.68,5.54,12,.75,"住宅控制週期 50 ms、預測時域 1 s；理想里程、無雜訊雷射，\n操作使用物理構型回授，抓持成立後採固定連接。",21)

    s=Slide("手臂模型驗證：短時預測誤差降低",3,source="論文第 4.2 節；表 4.3",seconds=80,
            note="每一格是各構型區域測試段與六個關節的平均 RMSE，預測長度為 50 ms，單位 mrad。三模型使用相同測試起點和實際命令，區域偏置只從訓練段取得，測試不重估。設定點模型配合區域偏置後平均誤差為 0.19 到 0.28 mrad，但這是已知命令下離線預測，不能換算成抓取精度或成功率。")
    s.table(["50 ms 平均 RMSE（mrad）","收合","中間","伸展"],[
        ["直接積分","5.89","5.36","6.45"],
        ["設定點模型，偏置為零","1.08","1.13","2.37"],
        ["設定點模型，區域偏置","0.28","0.19","0.25"],
    ],.62,1.61,[5.65,2.08,2.08,2.08],row_h=.83,size=22)
    s.text(.77,5.03,5.6,.85,"等效時間常數\n99.6–101.4 ms",27,PURPLE,True)
    s.text(7.08,5.03,5.5,.85,"偏置隨構型改變，\n僅描述延遲仍不足。",24,DARK)
    s.takeaway("證據範圍：無負載、固定驅動增益、已知作用命令下的離線預測。")

    s=Slide("動態導航場景：三種室內布局",3,source="論文第 4.3.1 節；圖 4.2",seconds=65,
            note="圖保持論文的三種布局與示例路線，使用 PowerPoint 裁切選取原圖各面板，未更動場景與軌跡。四種方法共用六十條最終路線及外層掃描防護，其中十五條情境曾依 GMPC 結果調整難度，故不是原始集合的獨立盲測。導航行人為腳本幾何模型，與住宅中具有物理碰撞器的行人條件不同。")
    panels=[("多房間",(0,.02,.5,.51)),("辦公室走廊",(.5,.02,1,.51)),("倉儲貨架",(0,.51,.5,1))]
    for k,(name,crop) in enumerate(panels):
        x=.45+k*4.20
        s.text(x,1.50,4.05,.48,name,25,PURPLE,True,"ctr")
        s.picture(C4/"navigation_layouts.png",x,2.03,4.04,3.83,crop=crop)
    s.takeaway("各方法共用路線與掃描防護；結果適用於論文所述的調整後情境集合。")

    s=Slide("導航比較：到達與間距改善，時間仍有取捨",3,source="論文第 4.3.2 節；表 4.4–4.5",seconds=90,
            note="長條是無碰撞到達路線數，不是所有路線都未碰撞。GMPC 到達五十八條，其中無碰撞到達五十二條，另有七條路線曾記錄碰撞。右側淨空為每條路線最小值的平均，負值表示幾何重疊。相對 DWB、RPP，GMPC 在共同到達子集合的通行時間較長；優勢在本集合的到達及間距，不能宣稱最快或完全安全。")
    label(s,"無碰撞到達（各 60 條路線）",.58,1.55,6.2,24)
    for k,(name,n,col) in enumerate([("GMPC",52,PURPLE),("MPPI",31,GRAY),("DWB",34,GRAY),("RPP",29,GRAY)]):
        y=2.35+k*.81
        s.text(.68,y-.06,1.18,.42,name,22,DARK,bold=k==0)
        bar(s,2.0,y,3.52,n,60,col,.36)
        s.text(5.68,y-.09,.66,.45,str(n),25,col,True)
    s.table(["方法","到達","平均最小淨空（m）"],[
        ["GMPC","58/60","0.096"],["MPPI","41/60","−0.004"],
        ["DWB","44/60","−0.008"],["RPP","50/60","−0.038"],
    ],6.93,1.69,[1.46,1.48,2.74],row_h=.74,size=20)
    s.takeaway("GMPC 仍有碰撞案例；相較 DWB、RPP 的通行時間較長，優勢不在所有指標。")

    s=Slide("導航消融：屏障與參考調整的作用",3,source="論文第 4.3.3 節；表 4.6",seconds=75,
            note="模組消融採二十條共同路線，各配置仍保留相同掃描防護與輪級限制。移除 CBF 後，平均最小淨空由 0.122 降至 0.024 m；移除參考調整後近距離行人交會的停留時間增加。僅速度調整雖有相近平均淨空，到達與無碰撞到達亦需共同看。各資料不能混同前一頁六十條路線的總體數據。")
    s.table(["配置","到達","無碰撞到達","平均最小淨空（m）"],[
        ["完整方法","20","18","0.122"],
        ["移除 CBF","19","14","0.024"],
        ["移除參考調整","19","15","0.064"],
        ["僅速度調整","18","17","0.119"],
    ],.62,1.60,[4.0,1.70,2.45,3.75],row_h=.77,size=22)
    s.text(.76,5.62,12,.52,"每配置 20 條共同路線；原始掃描防護與輪級限制持續啟用。",22,SOFT)
    s.takeaway("CBF 限制接近速度；參考調整改變交會時機，兩者共同影響導航行為。")

    s=Slide("操作策略比較：讓手臂動作與底盤行進重疊",3,source="論文第 4.4 節；表 4.7",seconds=80,
            note="移動中與停車操作使用相同全身控制器，因此這組比較驗證的是運動安排，而不是 MPC 與其他控制器的優劣。長條數值為完成案例平均完整任務時間，精確成對差從未四捨五入資料計算。一般縮短百分之十五，受限縮短百分之十三點八。停車策略包含其定義下的停穩與收臂等待。")
    label(s,"完整任務平均時間（s）",.65,1.52,11.9,24)
    for k,(name,m,p,pct) in enumerate([("一般空間",319.2,375.6,"15.0%"),("受限空間",327.6,380.1,"13.8%")]):
        y=2.25+k*1.87
        s.text(.75,y,2.3,.5,name,25,PURPLE,True)
        for j,(lab,val,c) in enumerate([("移動中操作",m,PURPLE),("停車操作",p,GRAY)]):
            yy=y+j*.66
            s.text(3.0,yy,1.9,.4,lab,21)
            bar(s,5.08,yy+.08,5.42,val,420,c,.34)
            s.text(10.60,yy,1.05,.43,f"{val:.1f}",23,c,True)
        s.text(11.77,y+.24,1.1,.66,pct,22,PURPLE,True,"ctr")
    s.takeaway("時間比較限完成任務案例；兩策略共用全身控制器，差異主要來自運動安排。")

    s=Slide("時間收益主要來自圓柱取放與抽屜取筆",3,source="論文第 4.4.2 節；表 4.8",seconds=65,
            note="這一頁用分段時間說明節省來源。一般空間抽屜段約節省 23.8 s、圓柱段約 14.4 s；受限空間分別 21.4 及 12.1 s。階段包含其間導航與等待，五段合計不含關門後返回起點的剩餘時間。圖片為論文受限空間流程的模擬重建。")
    s.picture(C4/"task_process_snapshots.png",.55,1.55,5.18,4.65)
    label(s,"平均階段節省時間（s）",6.10,1.60,6.55,24)
    s.table(["階段","一般空間","受限空間"],[
        ["圓柱取放收納","14.4","12.1"],
        ["開抽屜取筆收納","23.8","21.4"],
    ],6.08,2.38,[2.92,1.75,1.75],row_h=.88,size=20)
    s.text(6.20,4.95,6.18,1.00,"多次接近、展臂、放置與收臂，\n提供與底盤行進重疊的機會。",23)
    s.takeaway("完整流程的時間收益，來自可用空間與任務動作的共同安排。")

    s=Slide("住宅整合：兩種格局與行人條件",3,source="論文第 4.5.1 節；圖 4.6",seconds=65,
            note="兩種住宅格局分別加入有無行人條件，家具有相同類型但通路配置不同，格局二通路亦經調整。住宅行人使用有碰撞器的腳本運動，速度 0.15 或 0.1875 m/s，與導航幾何行人條件不同。這些是模擬情境，不能代表任意住宅或互動行人。")
    for k,(name,crop) in enumerate([("格局一",(0,0,1,.51)),("格局二",(0,.51,1,1))]):
        x=.55+k*6.40
        label(s,name,x,1.52,5.9,25)
        s.picture(C4/"e0_layouts.png",x,2.02,5.85,3.85,crop=crop)
    s.takeaway("開門通行 → 圓柱取放收納 → 抽屜取筆與關閉 → 回程開關門 → 返回起點")

    s=Slide("住宅整合時間：移動中操作與反應式控制",3,source="論文第 4.5.2 節；表 4.9–4.10",seconds=95,
            note="表格為各條件完成任務的平均時間。移動中相較停車的成對平均收益為 23.6 到 65.8 s，格局一有行人並非每個案例都較快。與依 Holistic 方法移植的反應式控制相比，四條件完成時間差皆未達顯著，不宣稱較優。反應式控制在格局二有行人的可用完成紀錄少於其餘條件，成對檢定只用雙方都完成的紀錄，所以平均差不必等於表內不同集合均值之差。本頁不提供成功率或可靠性排名。")
    s.table(["條件","移動中操作（s）","停車操作（s）","反應式控制（s）"],[
        ["格局一／無行人","319.2","375.6","320.8"],
        ["格局一／有行人","355.8","379.4","358.8"],
        ["格局二／無行人","338.1","391.4","338.4"],
        ["格局二／有行人","344.2","410.0","346.7"],
    ],.55,1.56,[3.25,2.95,2.95,3.05],row_h=.75,size=21)
    s.text(.72,5.53,12,.67,"移動中操作相較停車操作：配對完成案例平均縮短 23.6–65.8 s。",24,PURPLE,True)
    s.takeaway("與 Holistic 移植配置的完成時間差未達顯著；結果不能用來比較整體可靠性。")

    s=Slide("失敗情形、計算負擔與研究限制",3,source="論文第 4.6 節；表 4.11–4.13",seconds=95,
            note="反應式配置的末端追蹤未必同時滿足家具淨空、接近條件及持物判定，包含家具旁淨空不足、停在安全層邊界及抓持未成立。本研究移動中操作也有關抽屜夾持偏離、筆可達性不足、行人接觸和開門檢查未通過。兩配置共用執行前連桿幾何檢查，但反應式 QP 沒有同樣的家具屏障及開門位姿限制，不能把差異單獨歸因於預測時域。耗時是完整控制更新而非單次 QP；開門第九十五百分位超過五十毫秒，尚未完成一倍速實機驗證。")
    label(s,"操作仍受幾何與接觸條件限制",.63,1.56,6.1,24)
    s.bullets(["移動中操作：夾持偏離、\n筆的可達性不足、行人接觸", "反應式控制：家具旁淨空不足、\n停於安全層邊界、持物條件不成立"],.64,2.23,6.0,step=1.34,size=22)
    label(s,"控制更新耗時",7.02,1.56,5.65,24)
    s.table(["階段","中位數","第 95 百分位"],[
        ["門把接近","13.3 ms","29.2 ms"],
        ["開門","41.0 ms","54.9 ms"],
    ],7.02,2.26,[1.78,1.64,2.17],row_h=.78,size=19)
    s.text(7.10,4.80,5.40,1.15,"開門第 95 百分位超過 50 ms；\n尚未完成一倍速實機控制驗證。",22)
    s.takeaway("固定連接持物、理想感測與有限場景，仍限制對真實抓持及泛化能力的推論。")

    divider(5,"結論與未來工作","Conclusions and Future Work","以三項成果對應三個後續驗證方向，清楚分開已完成與尚待驗證的範圍。")

    s=Slide("結論與未來工作",4,source="論文第五章",seconds=85,
            note="總結三件事：位置介面模型改善離線短時預測；動態導航在測試集合改善到達與間距；共同全身控制使移動中操作在完成案例節省時間並串接住宅任務。接下來重點是實機辨識與計算、真實抓持接觸、感知與場景泛化，並透過固定條件消融分離各設計效益。最後邀請委員指教，不把模擬證據擴大成實機安全或可靠性保證。")
    label(s,"已完成的研究成果",.68,1.53,5.8,26)
    s.bullets(["建立位置命令介面相容的\n增廣全身預測模型", "整合障礙預測、參考調整\n與導航控制限制", "完成移動中操作與住宅任務\n之模擬整合與比較"],.68,2.24,5.9,step=1.24,size=23)
    label(s,"後續研究方向",7.08,1.53,5.55,26)
    s.bullets(["實機辨識、命令延遲\n與即時控制驗證", "真實抓持、摩擦與滑移，\n納入手臂及持物碰撞預測", "真實影像、未知家具與行人，\n以及補償方法的獨立消融"],7.08,2.24,5.55,step=1.24,size=23)
    s.text(.65,6.53,12.1,.48,"謝謝聆聽，敬請指教",25,PURPLE,True,"ctr")


def relationships(items):
    root=E.Element(f"{{{REL}}}Relationships",nsmap={None:REL})
    for rid,typ,target in items:
        E.SubElement(root,f"{{{REL}}}Relationship",Id=rid,Type=f"{NS['r']}/{typ}",Target=target)
    return xml(root)


def notes(slide):
    root=E.Element(f"{{{NS['p']}}}notes",nsmap=NS)
    tree=el("p:spTree",el("p:cSld",root))
    nv=el("p:nvGrpSpPr",tree)
    el("p:cNvPr",nv,id="1",name="")
    el("p:cNvGrpSpPr",nv);el("p:nvPr",nv);el("p:grpSpPr",tree)
    sp=el("p:sp",tree);nv=el("p:nvSpPr",sp)
    el("p:cNvPr",nv,id="2",name="講者備忘稿")
    el("p:cNvSpPr",nv)
    el("p:ph",el("p:nvPr",nv),type="body",idx="1")
    el("p:spPr",sp)
    body=el("p:txBody",sp);el("a:bodyPr",body);el("a:lstStyle",body)
    content=f"第 {slide.number} 頁｜{slide.title}\n建議時間：{slide.seconds} 秒\n\n{slide.note}\n\n來源：{slide.source or '依論文與模板編排'}\n圖片："+"；".join(slide.assets)
    for text in content.split("\n"):
        p=el("a:p",body);r=el("a:r",p)
        el("a:rPr",r,lang="zh-TW",sz="1200")
        el("a:t",r).text=text
    el("a:masterClrMapping",el("p:clrMapOvr",root))
    return xml(root)


def deps(part):
    return posixpath.join(posixpath.dirname(part),"_rels",posixpath.basename(part)+".rels")


def template_parts():
    with ZipFile(TEMPLATE) as z:
        all_parts={n:z.read(n) for n in z.namelist()}
    keep={}
    def walk(part):
        if part in keep:return
        keep[part]=all_parts[part]
        rp=deps(part)
        if rp not in all_parts:return
        keep[rp]=all_parts[rp]
        root=E.fromstring(all_parts[rp])
        for r in root:
            if r.get("TargetMode")=="External":continue
            target=posixpath.normpath(posixpath.join(posixpath.dirname(part),r.get("Target")))
            walk(target)
    walk("ppt/slideMasters/slideMaster1.xml")
    # Notes master is reused solely for note-page formatting.
    if "ppt/notesMasters/notesMaster1.xml" in all_parts:
        walk("ppt/notesMasters/notesMaster1.xml")
    for name,data in list(keep.items()):
        if re.fullmatch(r"ppt/(slideMasters/slideMaster|slideLayouts/slideLayout)\d+\.xml",name):
            root=E.fromstring(data)
            for sp in root.xpath("//p:sp[p:nvSpPr/p:nvPr/p:ph]",namespaces=NS):
                sp.getparent().remove(sp)
            keep[name]=xml(root)
    return keep


def write_deck():
    assert len(SLIDES)==TOTAL_SLIDES,len(SLIDES)
    package=template_parts()
    prs=E.Element(f"{{{NS['p']}}}presentation",nsmap=NS)
    el("p:sldMasterId",el("p:sldMasterIdLst",prs),id="2147483648",**{f"{{{NS['r']}}}id":"rId1"})
    if "ppt/notesMasters/notesMaster1.xml" in package:
        el("p:notesMasterId",el("p:notesMasterIdLst",prs),**{f"{{{NS['r']}}}id":"rId2"})
    idlst=el("p:sldIdLst",prs)
    prsrels=[("rId1","slideMaster","slideMasters/slideMaster1.xml"),
             ("rId2","notesMaster","notesMasters/notesMaster1.xml")]
    for s in SLIDES:
        rid=f"rId{s.number+2}"
        el("p:sldId",idlst,id=str(255+s.number),**{f"{{{NS['r']}}}id":rid})
        prsrels.append((rid,"slide",f"slides/slide{s.number}.xml"))
        s.rels.append((f"rId{len(s.rels)+1}","notesSlide",f"../notesSlides/notesSlide{s.number}.xml"))
        package[f"ppt/slides/slide{s.number}.xml"]=xml(s.root)
        package[f"ppt/slides/_rels/slide{s.number}.xml.rels"]=relationships(s.rels)
        package[f"ppt/notesSlides/notesSlide{s.number}.xml"]=notes(s)
        package[f"ppt/notesSlides/_rels/notesSlide{s.number}.xml.rels"]=relationships([
            ("rId1","notesMaster","../notesMasters/notesMaster1.xml"),
            ("rId2","slide",f"../slides/slide{s.number}.xml")])
    el("p:sldSz",prs,cx="12192000",cy="6858000",type="screen16x9")
    el("p:notesSz",prs,cx="6858000",cy="9144000")
    package["ppt/presentation.xml"]=xml(prs)
    package["ppt/_rels/presentation.xml.rels"]=relationships(prsrels)
    for name,data in MEDIA.values():package["ppt/media/"+name]=data
    root=E.Element(f"{{{REL}}}Relationships",nsmap={None:REL})
    E.SubElement(root,f"{{{REL}}}Relationship",Id="rId1",Type=f"{NS['r']}/officeDocument",Target="ppt/presentation.xml")
    E.SubElement(root,f"{{{REL}}}Relationship",Id="rId2",Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/core-properties",Target="docProps/core.xml")
    E.SubElement(root,f"{{{REL}}}Relationship",Id="rId3",Type=f"{NS['r']}/extended-properties",Target="docProps/app.xml")
    package["_rels/.rels"]=xml(root)
    cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties"
    dc="http://purl.org/dc/elements/1.1/"
    prop=E.Element(f"{{{cp}}}coreProperties",nsmap={"cp":cp,"dc":dc})
    E.SubElement(prop,f"{{{dc}}}title").text="動態環境下移動機械臂之幾何預測導航與全身協同操作｜預口試簡報"
    E.SubElement(prop,f"{{{dc}}}creator").text="陳文顥"
    E.SubElement(prop,f"{{{dc}}}description").text=f"{EDITION_LABEL}；依 proporsal_tsai.pptx 模板及 thesis__pre_ (15).pdf 製作。"
    package["docProps/core.xml"]=xml(prop)
    ep="http://schemas.openxmlformats.org/officeDocument/2006/extended-properties"
    prop=E.Element(f"{{{ep}}}Properties",nsmap={None:ep})
    E.SubElement(prop,f"{{{ep}}}Application").text="Editable OOXML presentation"
    E.SubElement(prop,f"{{{ep}}}Slides").text=str(TOTAL_SLIDES)
    E.SubElement(prop,f"{{{ep}}}Notes").text=str(TOTAL_SLIDES)
    E.SubElement(prop,f"{{{ep}}}PresentationFormat").text="On-screen Show (16:9)"
    package["docProps/app.xml"]=xml(prop)
    types=E.Element(f"{{{CT}}}Types",nsmap={None:CT})
    for ext,mime in [("rels","application/vnd.openxmlformats-package.relationships+xml"),("xml","application/xml"),("png","image/png"),("jpeg","image/jpeg"),("jpg","image/jpeg"),("svg","image/svg+xml")]:
        E.SubElement(types,f"{{{CT}}}Default",Extension=ext,ContentType=mime)
    mimes={"ppt/presentation.xml":"application/vnd.openxmlformats-officedocument.presentationml.presentation.main+xml",
           "docProps/core.xml":"application/vnd.openxmlformats-package.core-properties+xml",
           "docProps/app.xml":"application/vnd.openxmlformats-officedocument.extended-properties+xml"}
    for name in package:
        if re.fullmatch(r"ppt/slides/slide\d+\.xml",name):mimes[name]="application/vnd.openxmlformats-officedocument.presentationml.slide+xml"
        if re.fullmatch(r"ppt/slideLayouts/slideLayout\d+\.xml",name):mimes[name]="application/vnd.openxmlformats-officedocument.presentationml.slideLayout+xml"
        if re.fullmatch(r"ppt/slideMasters/slideMaster\d+\.xml",name):mimes[name]="application/vnd.openxmlformats-officedocument.presentationml.slideMaster+xml"
        if re.fullmatch(r"ppt/notesSlides/notesSlide\d+\.xml",name):mimes[name]="application/vnd.openxmlformats-officedocument.presentationml.notesSlide+xml"
        if re.fullmatch(r"ppt/notesMasters/notesMaster\d+\.xml",name):mimes[name]="application/vnd.openxmlformats-officedocument.presentationml.notesMaster+xml"
        if re.fullmatch(r"ppt/theme/theme\d+\.xml",name):mimes[name]="application/vnd.openxmlformats-officedocument.theme+xml"
    for name,mime in mimes.items():E.SubElement(types,f"{{{CT}}}Override",PartName="/"+name,ContentType=mime)
    package["[Content_Types].xml"]=xml(types)
    with ZipFile(DEST,"w",ZIP_DEFLATED) as z:
        for name,data in package.items():z.writestr(name,data)
    # Ensure all package-internal relationship targets exist.
    broken=[]
    for name,data in package.items():
        if not name.endswith(".rels"):continue
        base="" if name=="_rels/.rels" else name.rsplit("/_rels/",1)[0]
        for r in E.fromstring(data):
            if r.get("TargetMode")=="External":continue
            target=posixpath.normpath(posixpath.join(base,r.get("Target")))
            if target not in package:broken.append((name,target))
    assert not broken,broken
    bounds=[]
    for s in SLIDES:
        for x,y,w,h,label_ in s.bounds:
            if x<-.005 or y<-.005 or x+w>W+.01 or y+h>H+.01:
                bounds.append((s.number,label_,[x,y,w,h]))
    assert not bounds,bounds
    manifest={"template":str(TEMPLATE),"template_sha256":hashlib.sha256(TEMPLATE.read_bytes()).hexdigest(),
              "thesis":str(THESIS),"thesis_sha256":hashlib.sha256(THESIS.read_bytes()).hexdigest(),
              "slide_count":len(SLIDES),"total_suggested_seconds":sum(s.seconds for s in SLIDES),
              "slides":[{"number":s.number,"title":s.title,"seconds":s.seconds,"source":s.source,"assets":s.assets} for s in SLIDES],
              "media":MEDIA_MANIFEST,"checks":{"broken_relationships":broken,"out_of_slide_shapes":bounds}}
    (OUT/"圖表來源與核對.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    lines=[f"預口試簡報｜{EDITION_LABEL}", "依 proporsal_tsai.pptx 模板，採論文 thesis__pre_ (15).pdf 的內容與數據。",
           "封面日期暫用論文月份 2026 年 12 月；不沿用模板口試委員與日期。",
           "原始模板未修改。投影片內文字、表格與長條圖可編輯；研究圖片與公式為獨立圖片。",
           "每頁 PowerPoint 備忘稿已包含講述重點與來源。",
           f"逐頁建議講述時間合計 {sum(s.seconds for s in SLIDES)/60:.1f} 分鐘，不含提問、換頁與現場補充。",
           "操作及住宅時間比較限完成案例；模型結果為離線預測。未主張實機驗證或整體成功率。", ""]
    for s in SLIDES:
        lines.extend([f"{s.number:02}｜{s.title}（約 {s.seconds} 秒）",s.note,
                      "來源："+(s.source or "依論文與模板編排"),"圖片："+"；".join(s.assets),""])
    (OUT/"逐頁講稿與圖表來源.txt").write_text("\n".join(lines))
    print(json.dumps({"file":str(DEST),"slides":len(SLIDES),"size":DEST.stat().st_size,
                      "suggested_minutes":sum(s.seconds for s in SLIDES)/60},ensure_ascii=False))


if __name__=="__main__":
    build_content()
    write_deck()
