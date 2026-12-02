#!/usr/bin/env python3
"""Extend the Tsai-template proposal to 40 slides using all eight final reports.

Research claims and numerical results follow thesis__pre_ (15).pdf. The progress
reports supply explanatory material and selected conceptual illustrations;
historical benchmark statistics and superseded implementation claims are not
promoted to final thesis results.
"""
from pathlib import Path
import importlib.util
import hashlib
import json
import re

BASE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("proposal_base", BASE / "build_presentation.py")
d = importlib.util.module_from_spec(spec)
spec.loader.exec_module(d)
d.OUT = BASE / "40頁整合版"
d.OUT.mkdir(exist_ok=True)
d.ASSETS = d.OUT / "assets"
d.ASSETS.mkdir(exist_ok=True)
d.TOTAL_SLIDES = 40
d.EDITION_LABEL = "40 頁進度報告整合版"
d.DEST = d.OUT / "預口試簡報_40頁整合版.pptx"

S, label = d.Slide, d.label
P, DK, SOFT = d.PURPLE, d.DARK, d.SOFT
EXTRA = {}


def replace(slide, before, after):
    found = False
    for node in slide.root.xpath("//a:t", namespaces=d.NS):
        if node.text == before:
            node.text = after
            found = True
    if not found:
        raise ValueError((slide.title, before))


def connector(slide, x1, y1, x2, y2, color=P, arrow=True, dashed=False):
    assert x2 >= x1 and y2 >= y1
    shape = d.el("p:cxnSp", slide.tree)
    nv = d.el("p:nvCxnSpPr", shape)
    d.el("p:cNvPr", nv, id=slide.id, name="示意連線")
    slide.id += 1
    d.el("p:cNvCxnSpPr", nv)
    d.el("p:nvPr", nv)
    props = d.el("p:spPr", shape)
    d.xfrm(props, x1, y1, x2-x1, y2-y1)
    d.el("a:avLst", d.el("a:prstGeom", props, prst="line"))
    ln = d.el("a:ln", props, w="19050")
    d.fill(ln, color)
    if dashed:
        d.el("a:prstDash", ln, val="dash")
    if arrow:
        d.el("a:tailEnd", ln, type="triangle", w="sm", len="sm")
    slide.bounds.append((x1, y1, x2-x1, y2-y1, "native connector"))


def additional_content():
    s = S("住宅任務全貌與操作區域", 1,
          source="論文第 2.6 節；第 1 次報告第 3 頁、第 8 次報告第 5 頁", seconds=50,
          note="用整體任務建立後續方法的脈絡。任務依序經門口、茶几與抽屜，包含開門通行、圓柱移動抓放、抽屜取筆收納、關抽屜、回程關門與返回。第 1 次報告的導航與操作耦合動機保留，第 8 次報告的住宅任務配置作為圖解來源；最終流程依論文，不沿用早期任務規劃或尚未完成的目標。")
    s.picture(d.C2/"simulation_environment_map.png", .50, 1.55, 7.12, 4.60)
    steps = ["開門並穿越門口", "圓柱抓取與車尾收納", "開抽屜取筆與收納", "關閉抽屜", "回程通行與關門", "返回起點"]
    for k, text in enumerate(steps):
        y = 1.57+k*.76
        s.text(8.02, y, .48, .44, str(k+1), 24, P, True, "ctr")
        s.text(8.66, y, 4.02, .49, text, 23)
        if k < len(steps)-1:
            s.line(8.25, y+.51, .018, "CDB6CE", .20)
    s.takeaway("導航、抓持與機構操作共享機器人狀態，依量測與任務條件銜接。")
    EXTRA["mission"] = s

    s = S("底盤幾何誤差與局部預測模型", 2,
          source="論文第 3.1.2 節；第 2 次報告第 6 頁；Tang 等（2024）", seconds=65,
          note="底盤在 SE(2) 上表示平面位置和偏航。先由參考位姿的逆變換乘上目前位姿，取得相對變換，再取對數得到三維局部誤差。不是直接將各個角度主值相減。圖為相對位姿原理示意；每次控制更新均由量測重新計算幾何誤差。離散模型是小誤差與控制週期下的一次近似，不宣稱全域精確或套用全域穩定保證。第 2 次報告中的額外迭代設定未作為本版最終求解方式。")
    label(s, "由相對位姿取得追蹤誤差", .62, 1.53, 6.1, 24)
    s.equation(r"E_B=X_r^{-1}X_B,\qquad e_B=(\log E_B)^{\vee}", .67, 2.25, 6.5, .85)
    s.equation(r"e_{B,k+1}=A_{B,k}e_{B,k}+\Delta t\,\delta\xi_k", .67, 3.62, 6.5, .75)
    s.equation(r"A_{B,k}=I_3-\Delta t\,\mathrm{ad}(\xi_{r,k})", .67, 4.75, 6.5, .65)
    s.text(8.0, 1.63, 4.7, .50, "參考與目前位姿", 24, P, True)
    s.rect(8.00, 2.75, 1.08, .69, "E2D0E4", P, 1.2, geom="ellipse")
    s.text(8.10, 2.83, .88, .47, "→", 28, P, True, "ctr")
    s.text(7.65, 2.10, 2.35, .46, "參考位姿", 23, P, True, "ctr")
    s.rect(10.73, 4.13, 1.08, .69, "DCE5EC", d.BLUE, 1.2, geom="ellipse")
    s.text(10.84, 4.16, .86, .48, "↗", 28, d.BLUE, True, "ctr")
    s.text(10.22, 5.07, 2.65, .48, "目前位姿", 23, d.BLUE, True, "ctr")
    connector(s, 8.72, 3.37, 10.85, 4.27, color=SOFT, dashed=True)
    s.text(8.30, 3.69, 2.10, .47, "相對變換", 21, SOFT)
    s.takeaway("每次更新重新計算幾何誤差；預測模型的適用精度取決於偏差與離散步長。")
    EXTRA["geometry"] = s

    s = S("全身耦合：共同末端目標分配底盤與手臂運動", 2,
          source="論文第 3.1.3、3.3.3 節；第 5 次報告第 5 頁、第 7 次報告第 6 頁", seconds=65,
          note="圖中底盤側移後，手臂調整構型，使末端仍接近相同的世界目標。速度關係含底盤雅可比與手臂雅可比；此處手臂項是真實關節速度，不是設定點變化率。手臂命令須先經位置追蹤模型影響預測構型。局部末端殘差對兩組命令均有敏感度，因此同一平方追蹤成本產生交叉項，將底盤及手臂耦合於同一個 QP。")
    s.picture(d.C3/"wholebody_motion_coupling.png", .60, 1.46, 12.1, 3.53)
    s.equation(r"{}^{W}\nu_E={}^WJ_B\,\xi_B+{}^WJ_A\,\dot q_a", .77, 5.14, 11.75, .77)
    s.takeaway("末端殘差同時依賴兩組命令，使最佳化共同決定底盤與手臂的運動分配。")
    EXTRA["coupling"] = s

    s = S("障礙表示：中心估測運動，表面樣本描述幾何", 2,
          source="論文第 3.4.1 節；第 3 次報告第 7 頁、第 4 次報告第 7 頁", seconds=60,
          note="雷射先經有效距離、自身回波篩選與座標轉換形成群集，再進行軌跡關聯。中心位置用來估測平移速度，物件可見表面樣本用來描述避障幾何。同一群的表面樣本共用其估測平移速度，短暫遮蔽也僅有時間受限的外推。右圖以原生 PowerPoint 物件重繪第 4 次報告的表面點概念，不沿用舊報告中每群四點、0.20 m 間距等特定門檻。參考調整層與 CBF 的速度估測來源亦依論文區分。")
    stages = [("有效雷射回波", "篩選與座標轉換"), ("群集與關聯", "維持物件軌跡"), ("運動估測", "中心位置與速度"), ("未來幾何", "表面樣本外推")]
    for k, (a,b) in enumerate(stages):
        x=.60+k*3.18
        s.rect(x, 1.72, 2.83, 1.25, d.PALE, "D4BCD6", .7)
        s.text(x+.10, 1.92, 2.63, .43, a, 23, P, True, "ctr")
        s.text(x+.10, 2.48, 2.63, .37, b, 18.5, DK, align="ctr")
        if k<3:s.text(x+2.86, 2.11, .30, .44, "→", 23, P, True, "ctr")
    label(s, "中心軌跡用於平移速度估測", .68, 3.54, 5.9, 23)
    for x,y in [(1.20,5.02),(2.25,4.74),(3.30,4.40),(4.35,4.15)]:
        s.rect(x,y,.14,.14,d.BLUE,geom="ellipse")
    connector(s,1.27,5.09,4.44,5.09,color="BEB7C2",dashed=True,arrow=False)
    s.text(.80,5.54,5.60,.46,"由連續量測更新位置與運動狀態。",21)
    label(s, "可見表面用於避障幾何", 7.08, 3.54, 5.55, 23)
    s.rect(7.50,4.40,4.65,.42,"D6D9DD","94989E",.8)
    for k in range(18):s.rect(7.54+k*.26,4.91,.045,.045,"8B8B8B",geom="ellipse")
    for x in [7.80,8.88,9.96,11.04]:s.rect(x,4.86,.14,.14,P,geom="ellipse")
    s.text(7.17,5.54,5.35,.46,"保留量測表面，避免完整外接圓近似。",21)
    s.takeaway("表面樣本與中心速度各有用途；短暫遮蔽的外推未描述物件旋轉與變形。")
    EXTRA["perception"] = s

    s = S("原始掃描防護與輪級可執行限制", 2,
          source="論文第 3.3.2、3.4.5 節；第 4 次報告第 6、9 頁", seconds=60,
          note="防護直接使用有效掃描，處理未進入群集追蹤的近距離障礙。停止距離涵蓋基本間距、延遲、掃描年齡及減速需求；輪級限制表示平移與旋轉共用的致動能力。右圖截取第 4 次報告的圓盤與掃描幾何概念，計算以新版論文為準：圓盤底盤的法向旋轉速度為零，不沿用舊報告一般式的角速度項。有限投影與後續命令限制仍需核對；圓盤防護亦不涵蓋伸展手臂掃掠。")
    s.text(.67,1.52,12.0,.53,"命令平滑 → 原始掃描防護 → 輪級限制 → 實際輸入回授",25,P,True)
    s.picture(d.ASSETS/"第四次進度報告_第09頁.png",7.38,2.33,5.23,2.95,crop=(.61,.35,.93,.65),alt="第4次報告：圓盤底盤與原始掃描的近距離防護幾何示意")
    label(s,"接近越快，需要越大的減速距離",.68,2.64,6.3,23)
    s.equation(r"d_{\mathrm{stop}}=d_0+v_{\mathrm{app}}\tau_{\mathrm{eff}}+\frac{v_{\mathrm{app}}^2}{2a_{\mathrm{brake}}}+\epsilon",.70,3.49,6.45,.83)
    s.text(.74,4.85,6.25,.92,"保留切向移動與遠離能力，\n最終命令依防護及輪級條件核對。",23)
    s.takeaway("QP 避障與原始掃描防護分工處理；圓盤底盤防護未涵蓋伸展手臂掃掠。")
    EXTRA["shield"] = s

    s = S("從 RGB-D 目標幾何到可行操作選位", 2,
          source="論文第 3.5.2–3.5.3 節；第 7 次報告第 8 頁、第 8 次報告第 6 頁", seconds=60,
          note="左圖擷取第 7 次報告的 RGB 與深度，僅示意如何形成操作目標，不是新版模型測試集範例或本版的定位誤差統計，也不沿用舊觀測門檻。相機位姿必須使用影像取得時刻，避免以現在的機器人構型轉換較舊的深度點。右圖是論文的候選篩選原理：先檢查可達性和淨空，再對可行候選評估路程、可操作度、伸展與朝向。圖中候選不是實驗識別碼；皆為原理示意。")
    label(s,"影像與深度形成世界座標目標",.55,1.51,6.1,23)
    s.picture(d.ASSETS/"第七次進度報告_第08頁.png",.62,2.12,5.83,2.67,crop=(.185,.54,.723,.942),alt="第7次報告：RGB影像與光軸深度概念示例，非新版測試指標")
    s.equation(r"{}^WT_C(t_o)={}^WT_B(t_o)\,{}^BT_C(q_a(t_o))",.62,5.13,5.80,.59)
    label(s,"先排除不可行候選，再選操作位姿",6.97,1.51,5.80,23)
    s.picture(d.C3/"base_selection_topview.png",7.05,2.18,5.58,3.95)
    s.takeaway("時間對齊保留觀測幾何；操作選位同時考量導航可達、手臂構型與家具淨空。")
    EXTRA["selection"] = s

    s = S("移動中接近：關節展開銜接世界抓取線", 2,
          source="論文第 3.5.4 節；第 8 次報告第 7 頁", seconds=60,
          note="沿用第 8 次報告三階段圖解，但參數與定義依論文。首先承接當前實際關節構型，依本次操作選位建立目標構型；再以距離與時間受限的平滑進度展開手臂，末端參考由同時刻底盤構型計算。最後平滑併入世界抓取線，依底盤與 TCP 到達狀態推進，不保證只要底盤持續前進便一定可抓取。進度超出可達窗口須停止或回報任務層。")
    heads=[("承接目前構型","建立當次抓取構型與目標"),("前進與平滑展開","參考使用同時刻底盤構型"),("併入世界抓取線","依末端到達狀態完成對準")]
    for k,(a,b) in enumerate(heads):
        x=.64+k*4.19
        label(s,a,x,1.57,3.98,25)
        s.text(x,2.18,3.98,.94,b,22)
    s.picture(d.ASSETS/"第八次進度報告_第07頁.png",.54,3.16,12.22,2.86,crop=(.195,.669,.891,.983),alt="第8次報告：承接構型、移動展開、末端接近三階段示意")
    s.takeaway("接近進度受距離、時間與到達狀態限制，實際命令仍須滿足關節及輪級限制。")
    EXTRA["approach"] = s

    s = S("任務參考切換：世界目標與底盤相對持物", 2,
          source="論文第 3.6.3–3.6.4 節；第 7 次報告第 7、9 頁", seconds=60,
          note="抓取固定物件時追蹤世界座標目標，底盤移動須由手臂配合補償。持物運送改以底盤相對目標，底盤運動不直接改變此相對誤差。切換時先將實際末端位姿轉到新參考座標，作為相對參考起點，並保留實際關節位置、設定點與必要進度。這延續第 7 次報告概念，不引用其舊單次任務時間或放置誤差作為最終結果。")
    label(s,"抓取：世界固定目標",.58,1.54,6.1,25)
    label(s,"運送：底盤相對目標",7.00,1.54,5.7,25)
    s.picture(d.C3/"wholebody_motion_coupling.png",.48,2.23,6.15,2.59)
    s.picture(d.C3/"base_relative_carrying.png",6.87,2.23,6.05,2.59)
    s.text(.68,5.04,5.75,.69,"底盤改變位姿時，\n手臂配合維持世界目標。",22)
    s.text(7.10,5.04,5.53,.69,"手臂維持底盤相對位姿，\n可與後續導航同步執行。",22)
    s.equation(r"{}^BT_E^{\mathrm{sw}}=({}^WT_B^{\mathrm{sw}})^{-1}{}^WT_E^{\mathrm{sw}}",.76,5.94,11.75,.44)
    s.takeaway("切換以當下實際末端位姿承接，並延續關節位置、設定點及必要的參考進度。")
    EXTRA["switch"] = s

    s = S("模型辨識：追蹤係數相近，偏置隨構型改變", 3,
          source="論文第 4.2.1、4.2.3 節；圖 4.1；第 6 次報告第 5 頁", seconds=55,
          note="這頁將上一頁的模型誤差進一步連到辨識參數。三區六軸的等效時間常數在 99.6 至 101.4 ms，故後續共用追蹤係數；但第二關節的每物理步偏置約為 −0.67、0.77 與 2.31 mrad。這是逐步偏置 b，不是穩態關節偏移。區域偏置來自離線訓練，用於說明模型能力；住宅任務並非依構型查表，而是依量測更新與承接。低離線誤差不能作為線上偏置估測或末端積分的獨立消融證據。")
    s.picture(d.C4/"m0_parameters.png",.65,1.65,12.02,4.37)
    s.takeaway("追蹤係數可近似共用，仍須處理構型相關偏置；離線區域偏置不等同線上估測效果。")
    EXTRA["bias"] = s

    s = S("住宅代表案例：任務銜接與操作終態", 3,
          source="論文第 4.5.3 節；圖 4.8；第 8 次報告第 9 頁", seconds=65,
          note="以論文格局一有行人的移動中操作代表紀錄補充完整任務品質，數值以最終論文而非早期報告為準。完整時間 343.8 s，兩物件於解除固定連接後皆落入收納盒，底盤返回偏差 0.260 m、門角約 2.10 度、抽屜剩餘開度約 3.06 mm。開門、圓柱及回程門扇階段可見底盤移動與手臂伸出重疊；抽屜階段多於底盤近乎停止時完成。此為單一案例幾何品質，不取代誤差分布、完整物件外形或摩擦抓持驗證。")
    label(s,"底盤軌跡與操作階段",.60,1.52,6.2,24)
    s.picture(d.C4/"e0_representative_motion.png",.50,2.13,6.18,3.82,crop=(0,0,1,.495))
    s.table(["項目","代表案例終態"],[
        ["完整任務時間","343.8 s"],
        ["物件收納","兩物件解除連接後落入盒內"],
        ["底盤返回偏差","約 0.260 m"],
        ["門角","約 2.10°"],
        ["抽屜剩餘開度","約 3.06 mm"],
    ],7.02,1.67,[2.20,3.47],row_h=.76,size=20)
    s.takeaway("單一案例補充任務銜接與幾何終態，不能替代全部樣本分布或真實抓持驗證。")
    EXTRA["representative"] = s


def integrate():
    d.build_content()
    old = list(d.SLIDES)
    additional_content()
    # Reuse the original 30-slide story while inserting ten explanatory pages.
    order = [*old[:8], EXTRA["mission"], old[8], old[9], EXTRA["geometry"],
             old[10], old[11], EXTRA["coupling"], old[12], EXTRA["perception"],
             old[13], EXTRA["shield"], old[14], EXTRA["selection"], EXTRA["approach"],
             old[15], EXTRA["switch"], old[16], old[17], old[18], old[19],
             EXTRA["bias"], old[20], old[21], old[22], old[23], old[24], old[25],
             old[26], EXTRA["representative"], old[27], old[28], old[29]]
    assert len(order) == 40
    assert len({id(s) for s in order}) == 40
    d.SLIDES[:] = order
    for number, slide in enumerate(d.SLIDES, 1):
        slide.number = number
        for node in slide.root.xpath("//a:t", namespaces=d.NS):
            if node.text and re.fullmatch(r"\d+/40",node.text):
                node.text=f"{number}/40"
    agenda=old[1]
    for before,after in [("7–9 頁","7–10 頁"),("10–17 頁","11–25 頁"),
                         ("18–28 頁","26–38 頁"),("29–30 頁","39–40 頁")]:
        replace(agenda,before,after)
    vision=old[14]
    replace(vision,"視覺目標定位與可行操作選位","視覺前端：六類分割與時間對齊")
    vision.title="視覺前端：六類分割與時間對齊"
    vision.cs.set("name",vision.title)
    source_additions={
        4:"第 1 次報告第 3 頁的連續操作動機，按最終論文修訂。",
        8:"第 5 次報告第 5 頁的全身平台與運動學配置。",
        9:"第 1 次報告第 6 頁及第 5 次報告第 4 頁的系統資訊流；依論文更新全域規劃、狀態來源與全身控制。",
        12:"第 6 次報告第 5 頁的設定點模型；以論文實際關節位置、設定點與輸入符號重述。",
        13:"第 6 次報告第 6 頁的成本與限制概念；未沿用早期反覆 SQP 或其他已被修訂的求解敘述。",
        17:"第 8 次報告第 8 頁的機構操作與執行補償。",
        24:"第 8 次報告第 10 頁的移動中與停車比較；數值與完成案例範圍依最終論文。",
        25:"第 8 次報告第 10 頁的分段時間收益。",
        26:"第 8 次報告第 11 頁的住宅格局比較；時間、行人與反應式配置依論文補齊。",
    }
    for old_number,note in source_additions.items():
        old[old_number-1].note += "\n進度報告整合來源："+note
    # Slightly shorter delivery for retained slides keeps a 40-page talk practical.
    for slide in old:
        if slide.seconds > 45:
            slide.seconds=round(slide.seconds*.85/5)*5
    d.write_deck()
    write_integration_log()


def write_integration_log():
    names=["第一次","第二次","第三次","第四次","第五次","第六次","第七次","第八次"]
    adoption=[
        ("導航與接觸操作的共同任務動機、感知至控制資訊流",[4,9,10],"未採用早期 BT、A* 與數位孿生完成狀態等未列入最終論文的主張。"),
        ("底盤 SE(2) 幾何追蹤的圖解與模型脈絡",[12],"採最終論文局部離散誤差模型；未採早期迭代設定及舊基線數據。"),
        ("雷射量測、障礙群集、追蹤與預測的資訊處理",[17],"未採舊版 98% 與 2.2 ms 等測試結果或將 AMCL 配置等同控制位姿來源。"),
        ("表面點表示、近距離掃描防護與輪級可執行性",[17,19],"重繪表面樣本概念，保留掃描防護幾何示意；公式與參數以論文為準。"),
        ("九維全身運動學與平台介面",[8,10,13,15],"未採早期定點抽屜前饋流程作為目前共同全身控制方法。"),
        ("實際位置與設定點的十五維增廣模型、成本與限制",[13,14,16,29],"以論文的局部 QP 及模型驗證更新；未沿用舊求解敘述或舊次數結果。"),
        ("共同末端殘差耦合、RGB-D 目標幾何、世界與底盤相對參考切換",[15,20,21,24],"RGB-D 僅作概念圖；分割品質及任務時間以新版論文為準，不採早期單次放置誤差。"),
        ("住宅流程、操作選位、移動中接近、機構與補償、策略及格局比較",[9,21,22,23,25,33,34,35,36,37],"沿用三階段接近圖；住宅代表案例、失敗與反應式控制結論依論文補齊。"),
    ]
    records=[]
    for n,(name,(topic,pages,note)) in enumerate(zip(names,adoption),1):
        path=d.ROOT/"進度報告"/(name+"進度報告.pdf")
        records.append({"report":n,"path":str(path),"sha256":hashlib.sha256(path.read_bytes()).hexdigest(),
                        "adopted_concepts":topic,"slides":pages,"update_notes":note,"reviewed":True})
    path=d.OUT/"圖表來源與核對.json"
    manifest=json.loads(path.read_text())
    manifest["progress_reports"]=records
    manifest["authority_rule"]="實驗數字、模型符號、求解配置與結論範圍以 thesis__pre_ (15).pdf 為準；進度報告提供敘事與示意圖。"
    manifest["preserved_version"]="../預口試簡報_30頁初稿.pptx"
    path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    lines=["40 頁預口試簡報｜8 次最終進度報告採用對照",manifest["authority_rule"],
           "原始進度報告、模板及原 30 頁簡報均未覆寫。", ""]
    for rec in records:
        lines += [f"第 {rec['report']} 次進度報告",rec['path'],"採用："+rec['adopted_concepts'],
                  "對應簡報頁："+"、".join(map(str,rec['slides'])),rec['update_notes'],""]
    (d.OUT/"進度報告採用對照.txt").write_text("\n".join(lines))
    path=d.OUT/"逐頁講稿與圖表來源.txt"
    text=path.read_text()
    text=text.replace("依 proporsal_tsai.pptx 模板，採論文 thesis__pre_ (15).pdf 的內容與數據。",
                      "依 proporsal_tsai.pptx 模板，整合進度報告資料夾的 8 次最終報告；數據與研究結論採 thesis__pre_ (15).pdf。")
    path.write_text(text)


if __name__=="__main__":
    integrate()
