#!/usr/bin/env python3
"""12/16 第 17 頁改「與傳統 MPC 的差別」、原第 18＋19 頁合併為「全身增廣預測模型」，組成新版整份簡報。

用法：python3 組合17與18頁改版.py 來源.pptx 輸出.pptx
  來源＝proporsal_chen (3)_動畫版.pptx；新頁內容取自
  第17頁/預覽_17MPC對照版.pptx、第18頁_合併版/預覽_18合併版.pptx（產生投影片預覽.py 17MPC對照版 18合併版）。

做法：
- 第 17 頁（slide17.xml）：保留導覽列、標題、頁碼、參考文獻紫條與 GIF；其餘本文換成預覽頁本文，GIF 改到預覽頁的位置。
- 第 19 頁（slide19.xml）→ 合併頁：同上，標題改「全身運動學與增廣模型」，保留 [14] 參考文獻與 GIF。
- 第 18 頁（slide18.xml）整頁移除（含備忘稿與只有它用的公式圖）。
- 全部頁的「/37」改「/36」（頁碼本身是自動欄位）。
- 第 30 頁補上 Howard (4) 版的無碰撞到達百分比（52(86.7%)…）。
- 舊第 27 頁偏置估測一句拿掉「門把接近時更新，閉爪後凍結」。
- 兩頁備忘稿寫入口語講稿（講稿_17與18頁.md）。
"""
import re
import sys
import zipfile
from pathlib import Path

from PIL import Image

HERE = Path(__file__).resolve().parent
SRC, DST = sys.argv[1], sys.argv[2]
E = 914400

NAV = {"矩形 8", "矩形 9", "矩形 10", "矩形 16", "矩形 294", "文字方塊 14"}
TABS = {"研究背景", "研究系統", "研究方法", "實驗成果", "小結與未來工作"}   # 導覽列（各頁圖形名稱不一）
SHAPE_RE = r'<p:(sp|pic|grpSp|graphicFrame)>(?:(?!</p:\1>).)*?</p:\1>'


def shapes(x):
    """依出現順序回傳 (整段 XML, 名稱)。"""
    out = []
    tree = re.search(r'<p:spTree>(.*)</p:spTree>', x, re.S).group(1)
    for m in re.finditer(SHAPE_RE, tree, re.S):
        out.append((m.group(0), re.search(r'<p:cNvPr id="\d+" name="([^"]*)"', m.group(0)).group(1)))
    return out


def geom(blk):
    m = re.search(r'<a:off x="(-?\d+)" y="(-?\d+)"/><a:ext cx="(\d+)" cy="(\d+)"/>', blk)
    return tuple(int(v) for v in m.groups())


def set_geom(blk, g):
    return re.sub(r'<a:off x="-?\d+" y="-?\d+"/><a:ext cx="\d+" cy="\d+"/>',
                  '<a:off x="%d" y="%d"/><a:ext cx="%d" cy="%d"/>' % g, blk, 1)


def preview_body(pptx, gif_stand_in):
    """預覽頁本文圖形（去掉導覽列、標題、頁碼）、GIF 替身位置、媒體 {rId: (檔名, bytes)}。"""
    z = zipfile.ZipFile(pptx)
    x = z.read('ppt/slides/slide1.xml').decode()
    rels = z.read('ppt/slides/_rels/slide1.xml.rels').decode()
    rid = {m.group(1): m.group(2) for m in re.finditer(r'Id="(rId\d+)"[^>]*Target="([^"]+)"', rels)}
    body, gif_g = [], None
    for blk, name in shapes(x):
        if name in NAV or name.startswith(("投影片編號版面配置區", "頁尾版面配置區")):
            continue
        if name == gif_stand_in:
            gif_g = geom(blk)
            continue
        body.append(blk)
    media = {}
    for blk in body:
        for r in re.findall(r'r:embed="(rId\d+)"', blk):
            media[r] = (rid[r].split('/')[-1], z.read('ppt/' + rid[r].replace('../', '')))
    assert gif_g, gif_stand_in
    return body, gif_g, media


def transplant(x, rels, body, media, keep, gif_name, gif_g, tag, new_title=None, title_w=3.79):
    """slide XML：刪掉 keep 以外的本文、GIF 移位、插入新本文（形狀 id 重編、rId 重編）。回傳 (x, rels, 新媒體)。"""
    old = shapes(x)
    for blk, name in old:
        label = ''.join(re.findall(r'<a:t>([^<]*)</a:t>', blk))
        if (name in NAV or label in TABS or name.startswith(("投影片編號版面配置區", "頁尾版面配置區"))
                or name in keep):
            continue
        if name == gif_name:
            x = x.replace(blk, set_geom(blk, gif_g))
            continue
        x = x.replace(blk, '', 1)
    if new_title:
        t = next(b for b, n in shapes(x) if n == "文字方塊 14")
        cur = ''.join(re.findall(r'<a:t>([^<]*)</a:t>', t))
        nt = t.replace(f'<a:t>{cur}</a:t>', f'<a:t>{new_title}</a:t>', 1)
        g = geom(nt)
        nt = set_geom(nt, (g[0], g[1], int(title_w * E), g[3]))   # 標題框置中對齊：寬度比照原第 18 頁同標題
        assert nt != t
        x = x.replace(t, nt)
    next_id = max(int(i) for i in re.findall(r'<p:cNvPr id="(\d+)"', x)) + 1
    used = [int(r) for r in re.findall(r'Id="rId(\d+)"', rels)]
    next_rid = max(used) + 1
    remap, new_media = {}, {}
    for r, (fname, data) in media.items():
        nr = f'rId{next_rid}'
        next_rid += 1
        newname = f'{tag}_{fname}'
        remap[r] = nr
        new_media['ppt/media/' + newname] = data
        rels = rels.replace('</Relationships>',
                            f'<Relationship Id="{nr}" Type="http://schemas.openxmlformats.org/officeDocument/2006/'
                            f'relationships/image" Target="../media/{newname}"/></Relationships>')
    ins = []
    for blk in body:
        blk = re.sub(r'r:embed="(rId\d+)"', lambda m: f'r:embed="{remap[m.group(1)]}"', blk)
        blk = re.sub(r'<p:cNvPr id="\d+"', lambda m: f'<p:cNvPr id="{next_id}"', blk, 1)
        next_id += 1
        ins.append(blk)
    x = x.replace('</p:spTree>', ''.join(ins) + '</p:spTree>', 1)
    # 沒再用到的舊 rels（舊公式圖）拿掉
    for m in re.finditer(r'<Relationship Id="(rId\d+)"[^>]*Target="\.\./media/([^"]+)"/>', rels):
        if f'r:embed="{m.group(1)}"' not in x and f'r:link="{m.group(1)}"' not in x:
            rels = rels.replace(m.group(0), '')
    return x, rels, new_media


def notes_xml(x, paras):
    """備忘稿本文：body 版面配置區換成給定段落（沿用原 txBody 屬性）。"""
    m = re.search(r'(<p:sp>(?:(?!</p:sp>).)*?<p:ph type="body"[^>]*/>(?:(?!</p:sp>).)*?<p:txBody>)(.*?)(</p:txBody>)', x, re.S)
    assert m
    head = re.match(r'(<a:bodyPr[^>]*/>|<a:bodyPr[^>]*>.*?</a:bodyPr>)(<a:lstStyle/>|<a:lstStyle>.*?</a:lstStyle>)?', m.group(2), re.S)
    pre = head.group(0) if head else '<a:bodyPr/><a:lstStyle/>'
    esc = lambda s: s.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
    ps = ''.join(f'<a:p><a:r><a:rPr lang="zh-TW" altLang="en-US" dirty="0"/><a:t>{esc(p)}</a:t></a:r></a:p>' for p in paras)
    return x[:m.start(2)] + pre + ps + x[m.end(2):]


def speech():
    t = (HERE / '講稿_17與18頁.md').read_text(encoding='utf-8')
    out = {}
    for sec in re.split(r'^## ', t, flags=re.M)[1:]:
        head, _, body = sec.partition('\n')
        n = int(re.search(r'第 (\d+) 頁', head).group(1))
        out[n] = [p.strip() for p in body.strip().split('\n\n') if p.strip() and not p.startswith('>')]
    return out


zin = zipfile.ZipFile(SRC)
names = zin.namelist()
files = {n: zin.read(n) for n in names}
txt = lambda n: files[n].decode('utf-8')

pres_rels = txt('ppt/_rels/presentation.xml.rels')
rid_of = {m.group(2): m.group(1) for m in re.finditer(r'Id="(rId\d+)"[^>]*Target="slides/(slide\d+\.xml)"', pres_rels)}

# ---- 第 17 頁
# 12/17 Howard「17 有點太擁擠了，從以前的那個改」⇒ 不再移植對照表版預覽頁，回到原稿版面（兩點＋三組公式＋GIF＋下方段落），
# 只換兩處文字：第一點交代 GMPC 出處、下方段落改成傳統 MPC 與 GMPC 的差別（為何採用 GMPC）
x17 = txt('ppt/slides/slide17.xml')


def sp_span(x, name):
    i = x.index(f'name="{name}"')
    return x.rfind('<p:sp>', 0, i), x.index('</p:sp>', i) + 7


s, e = sp_span(x17, '文字方塊 7')
b7 = x17[s:e]
rp_plain = re.search(r'<a:r>(<a:rPr[^>]*>(?:(?!</a:rPr>).)*</a:rPr>)<a:t>全向底盤', b7, re.S).group(1)
rp_blue = re.search(r'<a:r>(<a:rPr[^>]*>(?:(?!</a:rPr>).)*</a:rPr>)<a:t>SE\(2\)</a:t>', b7, re.S).group(1)
rp_bold = rp_plain.replace('b="0"', 'b="1"', 1)


def runs(spec, sz=None):
    out = []
    for t, rp in spec:
        if sz:
            rp = rp.replace('<a:rPr ', f'<a:rPr sz="{sz}" ', 1)
        out.append(f'<a:r>{rp}<a:t>{t}</a:t></a:r>')
    return ''.join(out)


m = re.search(r'(<a:p><a:pPr(?:(?!</a:pPr>).)*</a:pPr>)((?:(?!<a:endParaRPr).)*)(<a:endParaRPr)', b7, re.S)
assert '全向底盤' in m.group(2)
b7n = b7[:m.start(2)] + runs([("底盤追蹤以 Tang 等人的", rp_plain), ("幾何模型預測控制（GMPC）", rp_blue),
                               (" [11] 為基礎，位姿以平面剛體運動群", rp_plain), ("SE(2)", rp_blue), ("表示", rp_plain)]) + b7[m.end(2):]
x17 = x17[:s] + b7n + x17[e:]

s, e = sp_span(x17, '文字方塊 29')
b29 = x17[s:e]
m = re.search(r'<a:p>(<a:pPr>(?:(?!</a:pPr>).)*</a:pPr>)(?:(?!</a:p>).)*</a:p>', b29, re.S)
ppr = m.group(1)
assert '相對變換' in m.group(0)
p_mpc = f'<a:p>{ppr}' + runs([("傳統 MPC：", rp_bold),
                              ("x、y、θ 當一般向量相減，偏航角跨越 ±π 時誤差跳 2π（右圖 b），且需反覆線性化", rp_plain)], 1700) + '</a:p>'
p_gmpc = f'<a:p>{ppr}' + runs([("GMPC：", rp_blue),
                               ("由相對變換取對數，誤差保持連續；小誤差模型為線性，可與手臂模型合成同一個 QP", rp_plain)], 1700) + '</a:p>'
b29n = b29[:m.start()] + p_mpc + p_gmpc + b29[m.end():]
x17 = x17[:s] + b29n + x17[e:]
files['ppt/slides/slide17.xml'] = x17.encode()

# ---- 第 19 頁 → 合併頁
b18, g18, m18 = preview_body(HERE / '第18頁_合併版/預覽_18合併版.pptx', '右_設定點追蹤響應_動畫_第一格')
x, r, nm = transplant(txt('ppt/slides/slide19.xml'), txt('ppt/slides/_rels/slide19.xml.rels'), b18, m18,
                      keep={"矩形 3", "文字方塊 11"}, gif_name="圖片 5", gif_g=g18, tag='s18merge',
                      new_title="全身運動學與增廣模型", title_w=4.69)
files['ppt/slides/slide19.xml'], files['ppt/slides/_rels/slide19.xml.rels'] = x.encode(), r.encode()
files.update(nm)

# ---- 移除原第 18 頁
rid18 = rid_of['slide18.xml']
p = txt('ppt/presentation.xml')
p2 = re.sub(r'<p:sldId id="\d+" r:id="%s"/>' % rid18, '', p)
assert p2 != p
files['ppt/presentation.xml'] = p2.encode()
files['ppt/_rels/presentation.xml.rels'] = re.sub(r'<Relationship Id="%s"[^>]*/>' % rid18, '', pres_rels).encode()
r18 = txt('ppt/slides/_rels/slide18.xml.rels')
notes18 = re.search(r'notesSlides/(notesSlide\d+\.xml)', r18).group(1)
drop = {'ppt/slides/slide18.xml', 'ppt/slides/_rels/slide18.xml.rels',
        f'ppt/notesSlides/{notes18}', f'ppt/notesSlides/_rels/{notes18}.rels'}
ct = txt('[Content_Types].xml')
for part in ('/ppt/slides/slide18.xml', f'/ppt/notesSlides/{notes18}'):
    ct2 = re.sub(r'<Override PartName="%s"[^>]*/>' % re.escape(part), '', ct)
    assert ct2 != ct, part
    ct = ct2
files['[Content_Types].xml'] = ct.encode()
for n in drop:
    files.pop(n)

# ---- 沒有任何關聯再用到的媒體檔移除
alltext = ''.join(v.decode('utf-8', 'ignore') for k, v in files.items() if k.endswith('.rels'))
for n in [k for k in files if k.startswith('ppt/media/')]:
    if f'media/{n.split("/")[-1]}"' not in alltext:
        files.pop(n)
        print('移除未再使用的媒體', n)

# ---- 頁數 /37 → /36；app.xml 投影片數
for n in list(files):
    if re.fullmatch(r'ppt/slides/slide\d+\.xml', n):
        s = txt(n)
        if '<a:t>/37</a:t>' in s:
            files[n] = s.replace('<a:t>/37</a:t>', '<a:t>/36</a:t>').encode()
app = txt('docProps/app.xml')
k = int(re.search(r'<Slides>(\d+)</Slides>', app).group(1))
files['docProps/app.xml'] = app.replace(f'<Slides>{k}</Slides>', f'<Slides>{k - 1}</Slides>').encode()

# ---- 第 30 頁：(4) 版的無碰撞到達百分比
s30 = txt('ppt/slides/slide30.xml')
for a, b in [('52', '52(86.7%)'), ('31', '31(51.7%)'), ('34', '34(56.7%)'), ('29', '29(48.3%)')]:
    assert s30.count(f'<a:t>{a}</a:t>') == 1, a
    s30 = s30.replace(f'<a:t>{a}</a:t>', f'<a:t>{b}</a:t>')
files['ppt/slides/slide30.xml'] = s30.encode()

# ---- 舊第 27 頁（執行補償與控制流程）：12/16 Howard「27 不要講到凍結，很奇怪很難懂」⇒ 拿掉更新／凍結時機
s27 = txt('ppt/slides/slide27.xml')
old27 = '<a:t>修正狀態預測：門把接近時更新，閉爪後凍結；</a:t>'
assert s27.count(old27) == 1
s27 = s27.replace(old27, '<a:t>以關節位置的預測誤差修正模型偏差；</a:t>')

# 12/16 Howard「那一頁的公式太難，可以用什麼圖解取代」⇒ 兩組公式圖換成圖解（第27頁/產生圖解.py）
EMU = 914400
FIG27 = [('式1_在途命令前推', 'rId3', '圖解_在途命令前推', '左_在途命令前推圖解.png', 'image901.png', 0.62, 2.95),
         ('式2_有界TCP補償', 'rId4', '圖解_有界TCP補償', '左_TCP積分補償圖解.png', 'image902.png', 0.62, 5.37)]
FIG_SCALE = .95   # 12/17 第三版圖解：兩張同一縮放比例（圖內 12 pt → 約 11.4 pt）；寬高依 PNG（300 dpi）換算


def shape_block(xml, key):
    """回傳含 key 的 <p:sp>／<p:pic> 區塊（唯一）。"""
    hits = [m for m in re.finditer(r'<p:(sp|pic)>.*?</p:\1>', xml, re.S) if key in m.group(0)]
    assert len(hits) == 1, (key, len(hits))
    return hits[0].group(0)


def move_y(xml, key, y):
    b = shape_block(xml, key)
    nb = re.sub(r'(<a:off x="\d+" y=")\d+(")', lambda m: f'{m.group(1)}{round(y * EMU)}{m.group(2)}', b, count=1)
    return xml.replace(b, nb)


rels27 = txt('ppt/slides/_rels/slide27.xml.rels')
for old_name, rid, new_name, png, media, x, y in FIG27:
    b = shape_block(s27, f'name="{old_name}"')
    w, h = Image.open(HERE / '第27頁' / png).size
    fw = w / 300 * FIG_SCALE
    cx, cy = round(fw * EMU), round(fw * h / w * EMU)
    nb = b.replace(f'name="{old_name}"', f'name="{new_name}"')
    nb = re.sub(r'descr="[^"]*"', f'descr="{new_name}"', nb)
    nb = re.sub(r'<a:off x="\d+" y="\d+"/><a:ext cx="\d+" cy="\d+"/>',
                f'<a:off x="{round(x * EMU)}" y="{round(y * EMU)}"/><a:ext cx="{cx}" cy="{cy}"/>', nb, count=1)
    s27 = s27.replace(b, nb)
    old_target = re.search(rf'Id="{rid}"[^>]*Target="\.\./media/([^"]+)"', rels27).group(1)
    rels27 = rels27.replace(f'Target="../media/{old_target}"', f'Target="../media/{media}"')
    files[f'ppt/media/{media}'] = (HERE / '第27頁' / png).read_bytes()
    files.pop(f'ppt/media/{old_target}')       # image53／image54 只有這頁用
s27 = move_y(s27, 'name="模型偏置與末端補償"', 4.22)
s27 = move_y(s27, '偏置估測', 4.60)
s27 = move_y(s27, '手臂連桿與夾爪的淨空', 6.85)   # 圖 2 變高，底部一行下移（此頁底部無參考文獻條）
files['ppt/slides/slide27.xml'] = s27.encode()
files['ppt/slides/_rels/slide27.xml.rels'] = rels27.encode()

# ---- 12/17 Howard「最一開始完全沒提到 GMPC」→「那四頁修改版也給我好了」：第 5、7、9、15 頁補 GMPC
s5 = txt('ppt/slides/slide5.xml')
pat5 = re.compile(r'(<a:r>(<a:rPr[^>]*b="1"[^>]*>(?:(?!</a:rPr>).)*</a:rPr>)<a:t>共同規劃底盤與手臂的運動</a:t></a:r>)'
                  r'(<a:r>(<a:rPr[^>]*>(?:(?!</a:rPr>).)*</a:rPr>)<a:t>。</a:t></a:r>)', re.S)
m5 = pat5.search(s5)
assert m5 and len(pat5.findall(s5)) == 1
blue5, plain5 = m5.group(2), m5.group(4)
add5 = (f'<a:r>{plain5}<a:t>此外，偏航角直接相減在跨越 ±π 時會跳變，因此底盤追蹤採用</a:t></a:r>'
        f'<a:r>{blue5}<a:t>幾何模型預測控制（GMPC）</a:t></a:r><a:r>{plain5}<a:t>。</a:t></a:r>')
s5 = s5[:m5.end()] + add5 + s5[m5.end():]
# 多一句使段落第五行排滿、多出第六行 ⇒ 左圖與圖說下移 0.30 in；右圖縮 90%（右緣不動）、上緣移到 3.62 in，圖說下移 0.10 in
for key, f in (('name="圖片 2"', lambda g: (g[0], g[1] + round(.30 * EMU), g[2], g[3])),
               ('name="文字方塊 12"', lambda g: (g[0], g[1] + round(.30 * EMU), g[2], g[3])),
               ('name="圖片 5"', lambda g: (g[0] + g[2] - round(g[2] * .9), round(3.62 * EMU), round(g[2] * .9), round(g[3] * .9))),
               ('name="文字方塊 7"', lambda g: (g[0], g[1] + round(.10 * EMU), g[2], g[3]))):
    b = shape_block(s5, key)
    s5 = s5.replace(b, set_geom(b, f(geom(b))))
files['ppt/slides/slide5.xml'] = s5.encode()

s7 = txt('ppt/slides/slide7.xml')
for a, b in [('<a:t>協調操作與環境互動。本研究進一步整合底盤</a:t>', '<a:t>協調操作與環境互動。本研究以 </a:t>'),
             ('<a:t>幾何預測</a:t>', '<a:t>GMPC</a:t>')]:
    assert s7.count(a) == 1, a
    s7 = s7.replace(a, b)
pat7 = re.compile(r'(<a:t>GMPC</a:t></a:r><a:r>(?:(?!</a:r>).)*?<a:t>)與手臂追蹤模型', re.S)
assert len(pat7.findall(s7)) == 1
s7 = pat7.sub(r'\1 為底盤追蹤基礎，進一步整合手臂追蹤模型', s7)
files['ppt/slides/slide7.xml'] = s7.encode()

s9 = txt('ppt/slides/slide9.xml')
a9 = '<a:t>以</a:t></a:r><a:r><a:rPr lang="zh-TW" altLang="zh-TW" sz="1600" b="1"'
assert s9.count(a9) == 1
s9 = s9.replace(a9, '<a:t>以延伸自 GMPC 的</a:t></a:r><a:r><a:rPr lang="zh-TW" altLang="zh-TW" sz="1600" b="1"')
files['ppt/slides/slide9.xml'] = s9.encode()

s15 = txt('ppt/slides/slide15.xml')
assert s15.count('<a:t>全身預測控制器</a:t>') == 1
files['ppt/slides/slide15.xml'] = s15.replace('<a:t>全身預測控制器</a:t>', '<a:t>全身預測控制器（W-GMPC）</a:t>').encode()

# ---- 備忘稿：口語講稿
sp = speech()
for slide, n in (('slide17.xml', 17), ('slide19.xml', 18)):
    nrel = re.search(r'notesSlides/(notesSlide\d+\.xml)', txt(f'ppt/slides/_rels/{slide}.rels')).group(1)
    files[f'ppt/notesSlides/{nrel}'] = notes_xml(txt(f'ppt/notesSlides/{nrel}'), sp[n]).encode()

with zipfile.ZipFile(DST, 'w', zipfile.ZIP_DEFLATED) as zout:
    for it in zin.infolist():
        if it.filename in files:
            zout.writestr(it, files.pop(it.filename))
    for n, data in files.items():
        zout.writestr(n, data)
print(DST)
