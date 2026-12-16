import sys
from PIL import Image
import numpy as np
def bands(pg, y0=0, y1=2122, x0=60, x1=1440, thr=140):
    a=np.asarray(Image.open(f'img/p-{pg:03d}.jpg').convert('L')).astype(int)[y0:y1, x0:x1]
    dark=(a<thr); rows=dark.sum(1); out=[]; inb=False
    for y,v in enumerate(rows):
        if v>0 and not inb: s=y; inb=True
        elif v==0 and inb: out.append((s+y0,y+y0)); inb=False
    res=[]
    for s,e in out:
        cols=np.where(dark[s-y0:e-y0].any(0))[0]
        res.append((s,e,e-s,cols.min()+x0,cols.max()+x0))
    return res
if __name__=='__main__':
    pg=int(sys.argv[1]); y0=int(sys.argv[2]); y1=int(sys.argv[3])
    for b in bands(pg,y0,y1): print(*b)
