"""把頁圖每條文字列的 y 起點標在左邊，方便對照 bands 輸出。用法：python3 ruler.py 頁索引 y0 y1 輸出.jpg"""
import sys
from PIL import Image, ImageDraw, ImageFont
from bands import bands
pg, y0, y1, out = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
im = Image.open(f'img/p-{pg:03d}.jpg').convert('RGB')
W, H = im.size
bs = bands(pg, y0, min(y1, H), 40, W - 40)
canvas = Image.new('RGB', (W + 170, y1 - y0), 'white')
canvas.paste(im.crop((0, y0, W, y1)), (170, 0))
d = ImageDraw.Draw(canvas)
f = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 20)
for s, e, h, xl, xr in bs:
    d.text((2, s - y0), f'{s}-{e} x{xl}', font=f, fill=(220, 0, 0))
    d.line([(150, s - y0), (170, s - y0)], fill=(220, 0, 0), width=2)
canvas.save(out, quality=85)
for b in bs: print(*b)
