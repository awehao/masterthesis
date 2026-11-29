#!/usr/bin/env python3
"""Draw a standalone top-view explanation of operation base selection.

Candidate locations, classifications, arm links and the route are schematic.
They are not outputs of navigation, IK, collision checking or an experiment.
The criteria follow Chapter 3, Section 3.5.3 of the local thesis.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
SOURCE = ROOT / '預口試論文/第三章_精簡重整版/03_ResearchMethodology.tex'
STEM = '操作選位_俯視原理示意_20261129'


def main():
    before = hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    plt = M.setup_rendering()
    from matplotlib.patches import Circle, Rectangle, FancyArrowPatch, FancyBboxPatch, PathPatch
    from matplotlib.path import Path as MplPath

    navy, blue = '#183B56', '#236D91'
    green, orange, red = '#24755B', '#C16D21', '#AF4750'
    fig = plt.figure(figsize=(12.8, 6.6), dpi=200)
    fig.patch.set_alpha(0)
    fig.text(.035, .948, '操作目標導引的底盤選位', fontsize=22,
             color=navy, weight='bold', va='top')
    fig.text(.035, .885, '俯視示意', fontsize=12.5, color='#617080', va='top')
    ax = fig.add_axes([.027, .105, .605, .74])
    ax.set(xlim=(-.15, 7.8), ylim=(-.05, 6.2), aspect='equal')
    ax.axis('off')

    # Furniture footprint, not a measured obstacle map.
    ax.add_patch(FancyBboxPatch((4.10, 3.20), 3.35, 2.35,
                 boxstyle='round,pad=0,rounding_size=.07',
                 facecolor='#E7EDF2', edgecolor='#8996A3', linewidth=1.4, zorder=1))
    ax.text(5.78, 5.16, '茶几佔用區域', ha='center', va='center',
            fontsize=15.5, color=navy, weight='bold', zorder=6)

    target = (4.68, 4.16)
    ax.add_patch(Circle(target, .19, fc='#F2C14E', ec='#8B641D', lw=1.5, zorder=9))
    ax.plot(*target, marker='+', ms=10, mew=1.8, color='#775215', zorder=10)
    ax.annotate('視覺估測目標', xy=target, xytext=(6.0, 4.35),
                fontsize=16, color=navy, weight='bold', ha='center', va='center',
                arrowprops={'arrowstyle':'-', 'color':'#8B641D', 'lw':1.3}, zorder=12)

    def base(x, y, theta, color, selected=False, current=False):
        radius = .40
        ax.add_patch(Circle((x,y), radius, fc='#E5F1EB' if selected else 'white',
                            ec=color, lw=2.4 if selected else 1.6,
                            ls='-' if (selected or current) else '--', zorder=5))
        # Direction arrow represents heading, not commanded motion.
        tip=(x+.29*np.cos(theta),y+.29*np.sin(theta))
        start=(x-.11*np.cos(theta),y-.11*np.sin(theta))
        ax.add_patch(FancyArrowPatch(start,tip,arrowstyle='-|>',
                     mutation_scale=13,lw=1.6,color=color,zorder=6))

    # A: illustrative unreachable candidate.
    base(1.15, 5.04, 0, red)
    ax.text(.18, 5.94, 'A  手臂無法到達', fontsize=15.5, color=red, weight='bold', va='top')
    ax.annotate('',xy=(1.15,5.45),xytext=(1.15,5.65),
                arrowprops={'arrowstyle':'-', 'color':red,'lw':1.0})

    # B: footprint demonstrably overlaps the drawn table footprint.
    base(5.80, 2.99, np.pi/2, red)
    ax.add_patch(Circle((5.80,2.99),.54,fill=False,ec=red,lw=1,ls=':',zorder=4))
    ax.annotate('B  底盤淨空不足',xy=(6.02,3.14),xytext=(7.48,1.90),
                fontsize=15.5,color=red,weight='bold',ha='right',va='center',
                arrowprops={'arrowstyle':'-', 'color':red,'lw':1.2},zorder=11)

    # C: chosen feasible candidate; arm link geometry is illustrative only.
    base(2.98, 4.16, 0, green, selected=True)
    arm=np.array([(2.98,4.16),(3.26,4.74),(3.92,4.57),target])
    ax.plot(arm[:,0],arm[:,1],color='white',lw=7,zorder=7)
    ax.plot(arm[:,0],arm[:,1],color=orange,lw=4.0,zorder=8)
    ax.scatter(arm[:-1,0],arm[:-1,1],s=42,facecolor='white',edgecolor=orange,
               linewidth=1.5,zorder=9)
    ax.annotate('C  選定位置',xy=(2.85,3.79),xytext=(.13,3.28),
                fontsize=17,color=green,weight='bold',ha='left',va='center',
                arrowprops={'arrowstyle':'-', 'color':green,'lw':1.4},zorder=12)

    # D: another feasible candidate, retained for scoring.
    base(4.68, 2.00, np.pi/2, blue)
    ax.annotate('D  其他可行候選',xy=(4.39,1.72),xytext=(3.10,.64),
                fontsize=15.5,color=blue,weight='bold',ha='left',va='center',
                arrowprops={'arrowstyle':'-', 'color':blue,'lw':1.1},zorder=12)

    # Current position and a schematic path to C.
    base(.95,.85,np.pi/2,blue,current=True)
    ax.text(.22,.13,'目前位置',fontsize=15.5,color=blue,weight='bold',va='bottom')
    path=MplPath([(.95,1.28),(1.70,1.60),(2.40,2.25),(2.84,3.66)],
                 [MplPath.MOVETO,MplPath.CURVE4,MplPath.CURVE4,MplPath.CURVE4])
    ax.add_patch(PathPatch(path,fill=False,ec=blue,lw=1.8,ls=(0,(4,3)),zorder=3))
    ax.add_patch(FancyArrowPatch((2.76,3.43),(2.85,3.67),arrowstyle='-|>',
                 color=blue,lw=1.5,mutation_scale=12,zorder=4))
    ax.text(.12,2.06,'接近路徑示意',fontsize=12.8,color=blue,
            bbox={'facecolor':'white','edgecolor':'none','pad':1.8},zorder=12)

    # Reading order and interpretation, kept separate from geometric labels.
    panel=fig.add_axes([.657,.15,.315,.72])
    panel.set(xlim=(0,4),ylim=(6,0))
    panel.axis('off')
    cards=[
        (.02,'01','先排除不可行位置',
         'A：手臂無法到達目標\nB：底盤淨空不足',blue),
        (2.04,'02','再比較可行候選',
         'C、D 通過可行性檢查後，\n比較路程、可操作度、\n手臂伸展程度與底盤朝向。',blue),
        (4.06,'03','輸出選位結果',
         '選定底盤位置與朝向 C，\n取得對應的手臂抓取構型。',green),
    ]
    texts=[]
    for y,n,title,body,color in cards:
        panel.add_patch(FancyBboxPatch((.01,y),3.98,1.82,
                       boxstyle='round,pad=0,rounding_size=.09',
                       fc='#F1F6FA' if n!='03' else '#EAF3EE',ec='none'))
        texts.append(panel.text(.17,y+.18,n,fontsize=14.5,color=color,
                                weight='bold',ha='left',va='top'))
        texts.append(panel.text(.72,y+.17,title,fontsize=16,color=navy,
                                weight='bold',ha='left',va='top'))
        texts.append(panel.text(.22,y+.70,body,fontsize=14.4,color=navy,
                                linespacing=1.35,ha='left',va='top'))
    fig.text(.036,.070,'圓形箭頭：底盤位姿　　橘色連桿：手臂構型　　藍色虛線：接近路徑',
             color='#4E6070',fontsize=11.8,va='center')
    fig.text(.036,.024,'選位原理示意；候選分類、手臂與路徑皆為示意，非實測選位結果。',
             color='#617080',fontsize=10.3,va='bottom')

    # Check the explanatory cards against their usable width before exporting.
    fig.canvas.draw()
    renderer=fig.canvas.get_renderer()
    for text in texts:
        box=text.get_window_extent(renderer)
        assert box.x1 <= panel.bbox.x1+1, text.get_text()
        assert box.y0 >= panel.bbox.y0-1, text.get_text()
    OUT.mkdir(parents=True,exist_ok=True)
    fig.savefig(OUT/f'{STEM}.png',dpi=240,transparent=True)
    fig.savefig(OUT/f'{STEM}.svg',transparent=True)
    fig.savefig(OUT/f'{STEM}.pdf',transparent=True)
    # An illustration-only export fits alongside the user's text/formulas.
    # Export the native vector geometry directly; do not crop a raster image.
    from matplotlib.transforms import Bbox
    compact = OUT/'操作選位_俯視示意圖_20261129'
    region = Bbox.from_bounds(0,0,8.15,5.72)
    for text in fig.texts:
        if text.get_position()[1] > .84:
            text.set_visible(False)
    for suffix in ['png','svg','pdf']:
        fig.savefig(compact.with_suffix('.'+suffix),dpi=240,
                    transparent=True,bbox_inches=region)
    plt.close(fig)
    assert before==hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    (OUT/f'{STEM}_來源.json').write_text(json.dumps({
        'source':str(SOURCE.relative_to(ROOT)),
        'source_sha256':before,
        'section':'3.5.3 可行操作區域與底盤目標選擇',
        'source_equation':'eq:ch3_operation_base_selection',
        'purpose':'Conceptual top-view explanation; not measured or computed selection output.',
        'candidates':{'A':'illustrative unreachable','B':'illustrative insufficient clearance',
                      'C':'illustrative selected feasible','D':'illustrative alternative feasible'},
        'source_unchanged':True,
    },ensure_ascii=False,indent=2))
    print(OUT/f'{STEM}.png')


if __name__=='__main__':
    main()
