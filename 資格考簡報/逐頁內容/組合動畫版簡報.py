"""複製 proporsal_chen (3).pptx，把各頁圖換成 GIF 動畫或新版 PNG（位置、大小、裁切設定不變）。

用法：python3 組合動畫版簡報.py ~/下載/"proporsal_chen (3).pptx" ~/masterthesis/資格考簡報/"proporsal_chen (3)_動畫版.pptx"
（各頁 GIF 先由各頁資料夾的 產生動畫.py 產生；第 21 頁圖變高，_slide21 把圖標題與條列下移。）

GIF：該頁 rels 改指向新檔（anim_slideN.gif）；舊 PNG 若沒有其他頁用到才拿掉。
PNG：同名直接換內容（第 14 頁標號版平面圖，畫布與原圖同尺寸）。
"""
import re, sys, zipfile
SRC, DST = sys.argv[1], sys.argv[2]
S = '/home/howardchen/masterthesis/資格考簡報/逐頁內容/'
GIF = {  # 頁: (原圖 media, 新 GIF)
    6: ('image7.png', '第06頁/右_設定點與實際關節位置_動畫.gif'),
    17: ('image16.png', '第17頁/右_旋轉與角度主值_動畫.gif'),   # 12/15 論文圖 3.1 動畫＋轉完疊 MPC／GMPC 對照
    19: ('image25.png', '第19頁/右_設定點追蹤響應_動畫.gif'),
    21: ('image37.png', '第21頁/左_障礙追蹤卡爾曼循環_動畫.gif'),   # 12/15 上下版：原圖動畫＋下方場景圖解
    22: ('image38.png', '第22頁/左_候選運動比較_動畫.gif'),
    23: ('image43.png', '第23頁/右_避障限制幾何示意_動畫.gif'),
    25: ('image46.png', '第25頁/左_底盤選位候選篩選與任務銜接_動畫.gif'),
    26: ('image49.png', '第26頁/左_門扇與抽屜操作俯視_動畫.gif'),
    30: ('image57.png', '第30頁/左_三種導航布局_動畫.gif'),
}
PNG = {'ppt/media/image14.png': '第14頁/左_住宅模擬環境_任務標號.png'}

E = 914400
def _move(x, shape_id, y=None, ext=None):
    """把 slide XML 中 cNvPr id＝shape_id 的形狀改 y 位置（吋）或 ext（吋）。"""
    m = re.search(r'<p:(sp|pic)>(?:(?!</p:\1>).)*?<p:cNvPr id="%d"(?:(?!</p:\1>).)*?</p:\1>' % shape_id, x, re.S)
    assert m, shape_id
    blk = m.group(0); new = blk
    if y is not None:
        new = re.sub(r'(<a:off x="-?\d+" y=")(-?\d+)(")', lambda q: q.group(1) + str(int(y * E)) + q.group(3), new, 1)
    if ext is not None:
        new = re.sub(r'<a:ext cx="\d+" cy="\d+"/>', '<a:ext cx="%d" cy="%d"/>' % (int(ext[0] * E), int(ext[1] * E)), new, 1)
    return x.replace(blk, new)

def _slide21(x):
    from PIL import Image
    w, h = Image.open(S + GIF[21][1]).size
    x = _move(x, 126, y=2.18, ext=(6.25, 6.25 * h / w))       # 循環圖＋場景圖解，上緣對齊右欄
    x = _move(x, 128, y=2.18 + 6.25 * h / w + 0.04)           # 圖標題
    x = _move(x, 130, y=2.18 + 6.25 * h / w + 0.44)           # 三項條列
    return x

GEOM = {'ppt/slides/slide21.xml': _slide21}            # 12/15「左右版變成上下版」：圖變高，圖標題與條列下移

zin = zipfile.ZipFile(SRC)
rels = {n: zin.read(f'ppt/slides/_rels/slide{n}.xml.rels').decode() for n in range(1, 200)
        if f'ppt/slides/_rels/slide{n}.xml.rels' in zin.namelist()}
drop = set()
for n, (old, _) in GIF.items():
    assert rels[n].count(f'../media/{old}') == 1, (n, old)
    if not any(f'../media/{old}"' in r for m, r in rels.items() if m != n):
        drop.add('ppt/media/' + old)
with zipfile.ZipFile(DST, 'w', zipfile.ZIP_DEFLATED) as zout:
    for it in zin.infolist():
        if it.filename in drop:
            continue
        data = zin.read(it.filename)
        m = re.fullmatch(r'ppt/slides/_rels/slide(\d+)\.xml\.rels', it.filename)
        if m and int(m.group(1)) in GIF:
            n = int(m.group(1))
            data = data.decode().replace(f'../media/{GIF[n][0]}"', f'../media/anim_slide{n}.gif"').encode()
        if it.filename in GEOM:
            data = GEOM[it.filename](data.decode()).encode()
        if it.filename in PNG:
            data = open(S + PNG[it.filename], 'rb').read()
        if it.filename == '[Content_Types].xml':
            t = data.decode()
            if 'Extension="gif"' not in t:
                t = t.replace('<Default Extension="png"', '<Default Extension="gif" ContentType="image/gif"/><Default Extension="png"', 1)
                assert 'Extension="gif"' in t
            data = t.encode()
        zout.writestr(it, data)
    for n, (_, path) in GIF.items():
        zout.write(S + path, f'ppt/media/anim_slide{n}.gif')
print(DST, '移除未再使用的原圖：', sorted(d.split('/')[-1] for d in drop))
