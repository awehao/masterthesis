#!/usr/bin/env python3
"""Apply the actual Tsai slide objects and typography to the 40-page content.

The earlier content remains the research source. Cover, contents, dividers,
navigation, page numbers, future-work graphics and closing page come from the
provided PPTX itself, rather than newly approximated decorations.
"""
from pathlib import Path
from copy import deepcopy
from zipfile import ZipFile
import importlib.util
import hashlib
import json
import posixpath
import re

from lxml import etree as E

BASE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("proposal40", BASE / "build_40_slides.py")
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
d = m.d
OUT = BASE / "40頁_學姐格式修正版"
OUT.mkdir(exist_ok=True)
ASSETS = OUT / "assets"
ASSETS.mkdir(exist_ok=True)
NS = d.NS
ORIG = {}
FORMAT_LOG = []
with ZipFile(d.TEMPLATE) as z:
    PARTS = {n:z.read(n) for n in z.namelist()}
for n in [1,2,3,4,10,11,15,16,24,25,33,34,35,36]:
    ORIG[n] = E.fromstring(PARTS[f"ppt/slides/slide{n}.xml"])


def content(sp):
    return "".join(sp.xpath(".//a:t/text()", namespaces=NS))


def rect_of(sp):
    xf = sp.find("p:spPr/a:xfrm",NS)
    if xf is None:
        xf = sp.find("p:xfrm",NS)
    if xf is None:
        return None
    off,ext=xf.find("a:off",NS),xf.find("a:ext",NS)
    return [int(v)/d.EMU for v in [off.get("x"),off.get("y"),ext.get("cx"),ext.get("cy")]]


def set_rect(sp,x,y,w,h):
    pr=sp.find("p:spPr",NS)
    xf=pr.find("a:xfrm",NS)
    if xf is not None:pr.remove(xf)
    d.xfrm(pr,x,y,w,h)
    # xfrm is the first DrawingML property in the schema.
    xf=pr.find("a:xfrm",NS);pr.remove(xf);pr.insert(0,xf)


def set_fill(pr,color):
    for node in list(pr):
        if E.QName(node).localname in {"solidFill","noFill","gradFill","pattFill","blipFill","grpFill"}:
            pr.remove(node)
    d.fill(pr,color)


def replace_text(sp,text,size=None,color=None,bold=None,spacing=None):
    body=sp.find("p:txBody",NS)
    paragraphs=body.findall("a:p",NS)
    p0=paragraphs[0] if paragraphs else E.Element(f"{{{NS['a']}}}p")
    ppr=p0.find("a:pPr",NS)
    rpr=p0.find("a:r/a:rPr",NS)
    if rpr is None:rpr=p0.find("a:fld/a:rPr",NS)
    for p in paragraphs:body.remove(p)
    for line in text.split("\n"):
        p=d.el("a:p",body)
        pp=deepcopy(ppr) if ppr is not None else d.el("a:pPr")
        p.append(pp)
        if spacing is not None:
            node=pp.find("a:lnSpc",NS)
            if node is not None:pp.remove(node)
            d.el("a:spcPct",d.el("a:lnSpc",pp),val=round(spacing*1000))
        r=d.el("a:r",p)
        rp=deepcopy(rpr) if rpr is not None else d.el("a:rPr",lang="zh-TW")
        r.append(rp)
        if size is not None:rp.set("sz",str(round(size*100)))
        if bold is not None:rp.set("b",str(int(bold)))
        if color is not None:set_fill(rp,color)
        d.el("a:t",r).text=line
        ep=deepcopy(rp);ep.tag=f"{{{NS['a']}}}endParaRPr";p.append(ep)
    return sp


def find_text(root,text):
    return next(sp for sp in root.findall("p:cSld/p:spTree/p:sp",NS) if content(sp)==text)


def use_original(s,n):
    s.root=deepcopy(ORIG[n])
    s.cs=s.root.find("p:cSld",NS);s.cs.set("name",s.title)
    s.tree=s.cs.find("p:spTree",NS)
    s.rels=[]
    rr=E.fromstring(PARTS[f"ppt/slides/_rels/slide{n}.xml.rels"])
    for r in rr:
        typ=r.get("Type").split("/")[-1]
        if typ in {"notesSlide","hyperlink"}:continue
        s.rels.append((r.get("Id"),typ,r.get("Target")))
        if typ=="image":
            path=posixpath.normpath(posixpath.join("ppt/slides",r.get("Target")))
            d.MEDIA["template:"+path]=(Path(path).name,PARTS[path])
    for node in s.root.xpath("//a:hlinkClick|//a:hlinkMouseOver",namespaces=NS):node.getparent().remove(node)
    s.id=1000
    s.bounds=[]
    s.assets=[]
    FORMAT_LOG.append({"slide":s.number,"original_slide_objects":n})


def cover(s):
    use_original(s,1)
    title=next(sp for sp in s.tree.findall("p:sp",NS) if content(sp).startswith("物理引導"))
    replace_text(title,"動態環境下移動機械臂之\n幾何預測導航與全身協同操作",size=36)
    en=next(sp for sp in s.tree.findall("p:sp",NS) if content(sp).startswith("Physics-Informed"))
    replace_text(en,"Geometric Model Predictive Control for Navigation and\nWhole-Body Manipulation of Mobile Manipulators in Dynamic Environments",size=16,spacing=105)
    # The actual two-line research title needs one extra English line.
    x,y,w,h=rect_of(en);set_rect(en,x,y,w,.55)
    bp=en.find("p:txBody/a:bodyPr",NS)
    for fit in list(bp):bp.remove(fit)
    bp.set("wrap","square")
    d.el("a:noAutofit",bp)
    replace_text(find_text(s.root,"碩士班研究生資格考試"),"碩士論文預口試",size=18,bold=True)
    info=next(sp for sp in s.tree.findall("p:sp",NS) if content(sp).startswith("指導教授"))
    replace_text(info,"指導教授：陳榮順 教授\n報告者：陳文顥\n國立清華大學 動力機械工程學系\n報告日期：2026 年 12 月",size=18,spacing=150)
    set_rect(info,2.02,4.293,9.4,1.863)
    s.note += "\n格式修正：直接保留原模板封面物件、標題位置、資訊底框、校系標誌與底部色條；未提供的口試委員不填入。"


def agenda(s):
    use_original(s,2)
    changes={
        "- 研究動機- 文獻回顧- 研究目標":"- 研究動機\n- 文獻回顧\n- 研究目標",
        "- 伺服器- 冷卻液分配單元":"- 移動機械臂\n- 任務場域\n- 控制架構",
        "- RC 熱網路- PINN 溫度預測模型":"- 全身預測模型\n- 動態導航\n- 協同操作",
        "- RC 參數擬合結果- PINN 預測成果":"- 模型驗證\n- 導航比較\n- 住宅整合",
        "- 未來工作":"- 未來工作",
    }
    for sp in s.tree.findall("p:sp",NS):
        text=content(sp)
        if text in changes:
            replace_text(sp,changes[text],size=16,spacing=150)
            x,y,w,h=rect_of(sp);set_rect(sp,x,y,w,max(h,1.3))
    assert not any("PINN" in content(sp) or "伺服器" in content(sp) for sp in s.tree.findall("p:sp",NS))


def section(s,native):
    use_original(s,native)
    # Section names and English captions intentionally follow the reference.
    names={3:("研究背景","Research Background"),10:("實驗場域","Experimental Environment"),
           15:("研究方法","Research Methodology"),24:("實驗成果","Experimental Results"),
           33:("小結與未來工作","Conclusions and Future Works")}
    s.title=names[native][0];s.cs.set("name",s.title)


def title_shape(s,title):
    sp=deepcopy(find_text(ORIG[4],"研究動機"))
    replace_text(sp,title,size=32,color=d.PURPLE,bold=True)
    for pp in sp.findall("p:txBody/a:p/a:pPr",NS):pp.set("algn","l")
    # The short reference title used horizontal auto-size; with a wider title
    # box LibreOffice centres it despite algn=l. Use a fixed text frame.
    bp=sp.find("p:txBody/a:bodyPr",NS)
    for child in list(bp):bp.remove(child)
    bp.set("wrap","square");bp.set("anchor","ctr")
    bp.set("lIns",d.inch(.1));bp.set("rIns",d.inch(.1))
    bp.set("tIns",d.inch(.025));bp.set("bIns",d.inch(.025))
    d.el("a:noAutofit",bp)
    set_rect(sp,.221,.658,12.73,.64)
    s.tree.append(sp)


def navigation(s):
    native=[4,11,16,25,34][s.section]
    labels=["研究背景","實驗場域","研究方法","實驗成果","小結與未來工作"]
    for sp in ORIG[native].findall("p:cSld/p:spTree/p:sp",NS):
        r=rect_of(sp)
        if r and abs(r[1])<.01 and content(sp) in labels:
            s.tree.append(deepcopy(sp))


def footer(s):
    # Use the actual reference footer coordinates; specify inherited size/color.
    for val,repl in [("34",str(s.number)),("/36","/40")]:
        sp=deepcopy(find_text(ORIG[34],val))
        replace_text(sp,repl,size=12,color="8B8B8B",bold=False)
        ph=sp.find("p:nvSpPr/p:nvPr/p:ph",NS)
        if ph is not None:ph.getparent().remove(ph)
        s.tree.append(sp)


def style_content(s,new_title):
    old_title=s.title
    for sp in list(s.tree):
        r=rect_of(sp)
        if r is None:continue
        text=content(sp)
        if r[1]<.60 or text==old_title or r[1]>=7.10:
            s.tree.remove(sp);continue
        if E.QName(sp).localname!="sp":continue
        body=sp.find("p:txBody",NS)
        if body is None:continue
        is_summary=abs(r[1]-6.56)<.03
        if is_summary:
            set_fill(sp.find("p:spPr",NS),None)
            replace_text(sp,"→ "+text,size=16,color=d.DARK,bold=False)
            set_rect(sp,.56,6.50,12.15,.57)
        else:
            for rp in sp.xpath(".//a:rPr|.//a:endParaRPr",namespaces=NS):
                size=float(rp.get("sz","1600"))/100
                if size>=26:target=20 if size<32 else 24
                elif size>=21:target=18 if rp.get("b")=="1" else 16
                elif size>=18:target=16
                else:target=size
                rp.set("sz",str(round(target*100)))
                clr=rp.find("a:solidFill/a:srgbClr",NS)
                if clr is not None and clr.get("val")==d.PURPLE:
                    # Purple is reserved primarily for the main template title.
                    clr.set("val",d.DARK if text not in {"→","↗"} else d.PURPLE)
        # Preserve editable diagrams, but remove purple/white dashboard card styling.
        for bp in sp.findall("p:txBody/a:p/a:pPr",NS):
            ls=bp.find("a:lnSpc/a:spcPct",NS)
            if ls is not None:ls.set("val","120000")
    s.title=new_title;s.cs.set("name",new_title)
    navigation(s);title_shape(s,new_title);footer(s)
    s.note += "\n格式修正：內文沿用學姐的五格導覽、32 pt 左上主標與右下頁碼；每頁來源保留於備忘稿，底部重點改為純文字。"
    s.bounds=[]


def table_style():
    def table(self,headers,rows,x,y,widths,row_h=.66,size=16,header_h=.52,aligns=None):
        # The reference literature table uses gray headers and light gray rows;
        # its result tables use purple headers and alternating lavender rows.
        lit=self.section==0
        yy=y
        for i,row in enumerate([headers]+rows):
            xx=x;rh=header_h if i==0 else row_h
            for k,(v,cw) in enumerate(zip(row,widths)):
                c=d.WHITE if i==0 else d.DARK
                bg=("A6A6A6" if lit else d.PURPLE) if i==0 else (("E7E7E7" if lit else "E5D4E7") if i%2 else ("F2F2F2" if lit else "F1E9F2"))
                self.rect(xx,yy,cw,rh,bg,d.WHITE,.65)
                self.text(xx+.055,yy+.035,cw-.11,rh-.07,v,16,c,bold=i==0,valign="ctr",
                          align=aligns[k] if aligns else ("l" if k==0 else "ctr"),spacing=112)
                xx+=cw
            yy+=rh
    d.Slide.table=table


def clear_body(s):
    for sp in list(s.tree):
        if E.QName(sp).localname not in {"nvGrpSpPr","grpSpPr"}:s.tree.remove(sp)
    s.assets=[];s.bounds=[];s.id=1000


def rebuild_motivation(s):
    clear_body(s)
    s.text(.66,1.45,12.0,1.20,
           "住宅任務需要機器人在家具與行人之間移動，並連續完成開門、取物與抽屜操作。\n"
           "底盤避障會改變末端與物件的相對位置，手臂可達範圍與機構幾何也會限制底盤運動。\n"
           "因此，導航路徑、手臂動作與操作時機需要共同安排。",16,spacing=150)
    for k,(crop,cap) in enumerate([((0,0,.5,.333),"開門與通行"),((.5,0,1,.333),"移動中抓取"),((0,.333,.5,.667),"抽屜機構操作")]):
        x=.54+k*4.20
        s.picture(d.C4/"task_process_snapshots.png",x,2.95,4.02,3.15,crop=crop)
        s.text(x,6.16,4.02,.40,cap,16,align="ctr")
    navigation(s);title_shape(s,"研究動機");footer(s);s.title="研究動機"


def rebuild_goals(s):
    clear_body(s)
    s.bullets(["建立與手臂位置命令介面相容的增廣模型，區分設定點與實際關節運動。",
               "結合障礙運動預測、導航參考調整與控制限制，處理動態交會。",
               "共同求解底盤與手臂命令，串接移動中抓取、收納、門扇與抽屜操作。"],.65,1.50,12.0,step=.55,size=16)
    s.picture(d.C2/"system_control_architecture.png",1.90,3.35,9.50,3.50)
    navigation(s);title_shape(s,"研究目標");footer(s);s.title="研究目標"


def rebuild_wholebody(s,extra):
    clear_body(s)
    s.picture(d.C3/"wholebody_motion_coupling.png",.47,1.50,6.55,3.20)
    s.text(.64,4.61,6.15,.53,"底盤與手臂共同調整，使 TCP 追蹤同一世界目標。",16)
    s.equation(r"{}^WT_E={}^WT_B\,{}^BT_A\,{}^AT_E(q_a)",7.10,1.72,5.65,.71)
    s.equation(r"\zeta_{k+1}=F_k\zeta_k+G_ku_k+d_k",7.10,2.85,5.65,.69)
    s.text(7.20,3.94,5.38,1.0,"位置設定點經伺服追蹤影響未來關節構型；\n末端追蹤成本耦合底盤與手臂的運動。",16,spacing=150)
    s.text(.66,5.45,5.6,.36,"預測狀態：15 維",18,bold=True)
    s.equation(r"\zeta=[e_B^{\top},q_a^{\top},s_a^{\top}]^{\top}",.66,5.99,5.6,.60)
    s.text(7.10,5.45,5.5,.36,"控制輸入：9 維",18,bold=True)
    s.equation(r"u=[\delta\xi^{\top},u_a^{\top}]^{\top}",7.10,5.99,5.5,.60)
    navigation(s);title_shape(s,"全身運動學與增廣模型");footer(s);s.title="全身運動學與增廣模型"
    s.note += "\n合併原全身耦合頁："+extra.note


def rebuild_prediction(s,extra):
    clear_body(s)
    s.bullets(["由雷射群集中心估測平移速度，保留表面樣本描述避障幾何。",
               "在共同時間軸預測底盤與障礙位置，比較維持速度、調速與側移。",
               "參考調整改變交會時機，QP 屏障與原始掃描防護限制接近速度。"],.65,1.50,12.1,step=.58,size=16)
    s.picture(d.C3/"dynamic_obstacle_prediction.png",.52,3.39,12.25,3.05)
    s.text(.65,6.57,12.0,.45,"→ 追蹤器使用群集中心估測運動，避障限制使用外推後的物件表面樣本。",16)
    navigation(s);title_shape(s,"障礙追蹤與動態導航");footer(s);s.title="障礙追蹤與動態導航"
    s.note += "\n合併雷射前端頁："+extra.note


def closing(s):
    clear_body(s)
    s.text(.66,1.45,12.0,.96,"本研究以底盤幾何模型為基礎，結合手臂設定點追蹤與共同操作參考，\n建立可串接動態導航、移動中抓取與住宅機構操作的全身預測控制架構。",16,spacing=150)
    s.bullets(["設定點模型配合區域偏置後，50 ms 離線預測平均 RMSE 為 0.19–0.28 mrad。",
               "動態導航測試中，GMPC 無碰撞到達 52/60 條路線；仍存在碰撞與時間取捨。",
               "移動中操作於完成案例較停車操作縮短 13.8–15.0% 的平均完整任務時間。"],.66,2.70,12.0,step=.59,size=16)
    s.picture(d.C2/"system_control_architecture.png",3.08,4.58,7.25,2.38)
    navigation(s);title_shape(s,"小結");footer(s);s.title="小結"
    s.source="論文第五章；第 4.2–4.5 節"
    s.note="總結三項證據：位置介面模型改善已知命令下的離線短時預測；動態導航改善本測試集合到達與間距但非完全無碰撞；共同全身控制使移動中操作於完成案例節省時間。與反應式配置完成時間的差異未達顯著，不能延伸為可靠性排名。"
    s.seconds=60


def future(s):
    use_original(s,35)
    boxes=[("優化 RC 熱網路結構與參數","實機模型與即時控制\n辨識實際伺服響應與命令延遲\n驗證控制更新與真實執行"),
           ("改進 PINN 隱藏層架構","真實抓持與接觸模型\n納入摩擦、滑移與抓持穩定性\n擴充手臂與持物碰撞預測"),
           ("整合至閉迴路控制架構","補償與模組獨立驗證\n固定條件比較各補償的效益\n檢查完整流程與失敗情形"),
           ("驗證模型","感知與場景泛化\n納入真實影像與未知家具\n擴充行人交會與遮蔽條件")]
    for sp in list(s.tree):
        t=content(sp)
        if E.QName(sp).localname in {"pic","grpSp"}:
            s.tree.remove(sp);continue
        if t.startswith("*TCN") or t in {"35","/36"}:
            s.tree.remove(sp);continue
        for prefix,value in boxes:
            if t.startswith(prefix):
                replace_text(sp,value,size=16,color=d.DARK,spacing=125)
                # Match the original bold first line and regular sub-lines.
                for p in sp.findall("p:txBody/a:p",NS)[1:]:
                    for r in p.findall("a:r/a:rPr",NS):r.set("b","0")
    # Preserve the reference's four hexagons, replacing the old thermal and
    # PINN icons with editable labels relevant to this research.
    hexagons=[sp for sp in s.tree.findall("p:sp",NS) if sp.find("p:spPr/a:prstGeom",NS) is not None and sp.find("p:spPr/a:prstGeom",NS).get("prst")=="hexagon"]
    ordered=sorted(hexagons,key=lambda sp:(round(rect_of(sp)[1],1),rect_of(sp)[0]))
    for sp,text in zip(ordered,["控制","感知","抓持","驗證"]):
        x,y,w,h=rect_of(sp)
        s.text(x,y+h/2-.24,w,.48,text,18,d.WHITE,True,"ctr","ctr")
    s.rels=[r for r in s.rels if r[1]!="image"]
    for key in list(d.MEDIA):
        if key.startswith("template:"):d.MEDIA.pop(key)
    footer(s);s.title="未來工作";s.cs.set("name",s.title)
    s.source="論文第 5.3 節"
    s.note="四項後續工作：實際伺服模型與即時控制；真實抓持、摩擦滑移與持物碰撞；真實影像、未知家具及行人；固定條件下分離各補償與模組效益。這些項目尚待完成，不當作目前研究已驗證的能力。"
    s.seconds=55


def thanks(s):
    use_original(s,36)
    replace_text(find_text(s.root,"碩士班研究生資格考試"),"碩士論文預口試",size=18,bold=True)
    s.title="Thank You";s.cs.set("name",s.title)
    s.note="謝謝各位委員聆聽，敬請指教。";s.source="沿用學姐原模板致謝頁";s.seconds=5


def reindex_shapes(s):
    # Cloned page objects share IDs with editable research content.
    for i,node in enumerate(s.root.xpath("//p:cNvPr",namespaces=NS),1):node.set("id",str(i))
    rid_map={rid:f"rId{i}" for i,(rid,typ,target) in enumerate(s.rels,1)}
    for node in s.root.iter():
        for attr,value in list(node.attrib.items()):
            if attr.startswith("{"+NS["r"]+"}") and value in rid_map:node.set(attr,rid_map[value])
    s.rels=[(rid_map[rid],typ,target) for rid,typ,target in s.rels]


def main():
    # Build research content in memory, leaving both earlier delivered versions intact.
    table_style()
    old_write=d.write_deck;old_log=m.write_integration_log
    d.write_deck=lambda:None;m.write_integration_log=lambda:None
    m.integrate()
    d.write_deck=old_write;m.write_integration_log=old_log
    old=list(d.SLIDES)
    # Two repeated explanatory pages are merged, making room for the exact
    # reference ending: section divider, summary, future work and Thank You.
    merged={15:13,17:18}
    order=[s for n,s in enumerate(old,1) if n not in merged]
    # Existing combined ending becomes summary; future and thanks add two pages.
    fut=d.Slide("未來工作",4,source="論文第 5.3 節",seconds=55)
    thank=d.Slide("Thank You",4,layout=3,seconds=5)
    order += [fut,thank]
    assert len(order)==40
    d.SLIDES[:]=order
    d.OUT=OUT;d.ASSETS=ASSETS;d.DEST=OUT/"預口試簡報_40頁_學姐格式修正版.pptx"
    d.EDITION_LABEL="40 頁學姐原格式修正版"
    # Keep newly generated assets separate; copied report pictures continue to
    # reference their verified original assets in the earlier content folder.
    titles={4:"研究動機",5:"文獻回顧",6:"研究目標",8:"移動機械臂",9:"住宅任務場域",10:"整體控制架構",
            12:"底盤幾何誤差模型",13:"全身運動學與增廣模型",14:"手臂設定點追蹤模型",16:"全身預測控制的成本與限制",
            18:"障礙追蹤與動態導航",19:"近距離防護與輪級限制",20:"視覺目標定位",21:"目標幾何與操作選位",
            22:"移動中接近與抓取參考",23:"門扇與抽屜機構操作",24:"世界與底盤相對參考",25:"命令延遲與追蹤補償",
            27:"實驗設計與模擬條件",28:"手臂模型驗證",29:"手臂追蹤係數與偏置",30:"動態導航的三種布局",
            31:"導航比較結果",32:"導航模組消融",33:"移動中與停車操作比較",34:"操作階段的時間比較",
            35:"住宅格局與行人條件",36:"住宅整合時間比較",37:"住宅代表案例",38:"失敗情形與研究限制",40:"小結"}
    original_number={id(s):n for n,s in enumerate(old,1)}
    for i,s in enumerate(order,1):
        s.number=i
        n=original_number.get(id(s))
        if n==1:cover(s)
        elif n==2:agenda(s)
        elif n in {3,7,11,26,39}:section(s,{3:3,7:10,11:15,26:24,39:33}[n])
        elif s is fut:future(s)
        elif s is thank:thanks(s)
        else:style_content(s,titles[n])
        if n==4:rebuild_motivation(s)
        if n==6:rebuild_goals(s)
        if n==13:rebuild_wholebody(s,old[14])
        if n==18:rebuild_prediction(s,old[16])
        if n==40:closing(s)
        reindex_shapes(s)
    d.write_deck()
    mapping={oldn:next(s.number for s in order if s is old[(merged.get(oldn,oldn))-1]) for oldn in range(1,41)}
    manifest_path=OUT/"圖表來源與核對.json"
    manifest=json.loads(manifest_path.read_text())
    previous=json.loads((BASE/"40頁整合版/圖表來源與核對.json").read_text())
    for rec in previous["progress_reports"]:
        rec["slides"]=sorted(set(mapping[n] for n in rec["slides"]))
    manifest.update({"progress_reports":previous["progress_reports"],"authority_rule":previous["authority_rule"],
                     "format":"原始模板物件：封面、目錄、五個章節頁、五格導覽、32 pt 主標、右下頁碼、未來工作與致謝頁",
                     "format_objects":FORMAT_LOG,"earlier_versions_preserved":True,"old_to_new_slides":mapping})
    manifest_path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    (OUT/"格式修正說明.txt").write_text(
        "40 頁學姐格式修正版\n"
        "直接沿用 proporsal_tsai.pptx 的原始物件與定位：封面、目錄、五個章節頁、導覽列、主標、頁碼、未來工作圖形與致謝頁。\n"
        "內文依原稿採黑色 16 pt、主標 32 pt、黑色次標 18–20 pt；文獻表採灰底、結果表採紫色表頭與淡紫列。\n"
        "移除上一版自加的頁尾重點色帶與目錄頁碼範圍，來源保留於 PowerPoint 備忘稿及逐頁講稿。\n"
        "合併全身耦合與增廣模型、雷射追蹤與動態導航兩組重複頁；結尾分為小結、未來工作、Thank You，合計仍為 40 頁。\n"
        "最新論文數據與原始來源不變。原模板、30 頁與前一版 40 頁檔案均保留。\n")


if __name__=="__main__":main()
