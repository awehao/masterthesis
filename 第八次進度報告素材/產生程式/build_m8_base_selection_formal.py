#!/usr/bin/env python3
"""A publication-style standalone operation-selection schematic.

All candidate classifications, geometry and arm links remain conceptual.
No navigation, inverse-kinematics or experimental results are synthesized.
The existing diagrams and research sources are not overwritten.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / '第八次進度報告素材/第八次進度報告簡報/簡報插圖'
SOURCE = ROOT / '預口試論文/第三章_精簡重整版/03_ResearchMethodology.tex'
STEM = '操作選位_俯視示意圖_正式版_20261129'


def main(comparison=False):
    before = hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    plt = M.setup_rendering()
    plt.rcParams['mathtext.fontset'] = 'stix'
    from matplotlib.patches import Circle, Rectangle, FancyArrowPatch, PathPatch
    from matplotlib.path import Path as MplPath

    ink, grey, muted, accent = '#252B33', '#737C87', '#606973', '#214D70'
    fig = plt.figure(figsize=(8.4, 7.4 if comparison else 6.65), dpi=240)
    fig.patch.set_alpha(0)
    ax = fig.add_axes([.035, .235, .93, .745] if comparison else [.035, .145, .93, .83])
    ax.set(xlim=(-.25, 7.9), ylim=(-.15, 6.42), aspect='equal')
    ax.axis('off')
    labels = []

    # A planar footprint for the clearance illustration, not a measured map.
    ax.add_patch(Rectangle((4.10,3.20),3.35,2.35,
                           fc='#F1F2F4',ec='#9299A1',lw=1.0,zorder=1))
    labels.append(ax.text(5.78,5.17,'茶几平面投影',fontsize=14.5,color=muted,
                          ha='center',va='center',zorder=5))

    def base(x, y, theta, *, selected=False, current=False):
        color = accent if selected else (ink if current else grey)
        ax.add_patch(Circle((x,y),.40,
                     fc='#E9EFF4' if selected else 'white',
                     ec=color,lw=1.8 if selected else 1.1,
                     ls='-' if (selected or current) else (0,(4,2.5)),zorder=4))
        p0=(x-.11*np.cos(theta),y-.11*np.sin(theta))
        p1=(x+.28*np.cos(theta),y+.28*np.sin(theta))
        ax.add_patch(FancyArrowPatch(p0,p1,arrowstyle='-|>',
                     mutation_scale=10.5,lw=1.05,color=color,zorder=5))

    target=(4.68,4.16)
    ax.add_patch(Circle(target,.145,fc='white',ec=ink,lw=1.1,zorder=9))
    ax.plot(*target,marker='+',ms=8,mew=1.0,color=ink,zorder=10)
    labels.append(ax.annotate('視覺估測之操作目標',xy=target,xytext=(6.03,4.34),
                  ha='center',va='center',fontsize=14.1,color=ink,
                  arrowprops={'arrowstyle':'-','color':muted,'lw':.8},zorder=11))

    # Rejected candidate A, shown far from the target (schematic only).
    base(1.15,5.04,0)
    labels.append(ax.annotate('候選 A：不可達\n未滿足手臂可達條件',
                  xy=(1.15,5.45),xytext=(.02,6.20),
                  fontsize=13.7,color=ink,ha='left',va='top',linespacing=1.35,
                  arrowprops={'arrowstyle':'-','color':grey,'lw':.8},zorder=12))

    # Rejected candidate B overlaps the schematic furniture footprint.
    base(5.80,2.99,np.pi/2)
    ax.add_patch(Circle((5.80,2.99),.54,fill=False,ec=grey,
                        lw=.8,ls=(0,(1,2)),zorder=3))
    labels.append(ax.annotate('候選 B：淨空不足\n未滿足底盤淨空限制',
                  xy=(6.09,2.79),xytext=(7.55,1.72),
                  fontsize=13.7,color=ink,ha='right',va='center',linespacing=1.35,
                  arrowprops={'arrowstyle':'-','color':grey,'lw':.8},zorder=12))

    # Selected feasible candidate C, including an illustrative joint chain.
    base(2.98,4.16,0,selected=True)
    arm=np.array([(2.98,4.16),(3.26,4.74),(3.92,4.57),target])
    ax.plot(arm[:,0],arm[:,1],color='white',lw=4.3,zorder=6)
    ax.plot(arm[:,0],arm[:,1],color=ink,lw=2.2,zorder=7)
    ax.scatter(arm[:-1,0],arm[:-1,1],s=25,facecolor='white',
               edgecolor=ink,linewidth=.95,zorder=8)
    labels.append(ax.annotate('候選 C：可行（圖示選定）' if comparison else '候選 C：選定操作位姿 $b^{*}$',
                  xy=(2.79,3.81),xytext=(.02,3.30),
                  fontsize=14.3,color=accent,ha='left',va='center',
                  arrowprops={'arrowstyle':'-','color':accent,'lw':.9},zorder=12))
    labels.append(ax.annotate('手臂構型 $q_{a,C}$' if comparison else '手臂構型 $q_a^{*}$',
                  xy=(3.56,4.66),xytext=(2.75,5.80),
                  fontsize=14.3,color=ink,ha='left',va='center',
                  arrowprops={'arrowstyle':'-','color':grey,'lw':.8},zorder=12))

    # Alternative feasible candidate D; scoring itself is not simulated here.
    base(4.68,2.00,np.pi/2)
    if comparison:
        # Illustrate that both C and D have candidate arm configurations.
        # This is a drawn linkage, not an inverse-kinematics result.
        other_arm=np.array([(4.68,2.00),(4.25,2.65),(4.95,3.35),target])
        ax.plot(other_arm[:,0],other_arm[:,1],color='white',lw=3.0,zorder=6)
        ax.plot(other_arm[:,0],other_arm[:,1],color=grey,lw=1.3,
                ls=(0,(4,2.5)),zorder=7)
        ax.scatter(other_arm[:-1,0],other_arm[:-1,1],s=20,
                   facecolor='white',edgecolor=grey,linewidth=.8,zorder=8)
    labels.append(ax.annotate('候選 D：可行' if comparison else '候選 D：可行操作位姿',
                  xy=(4.39,1.72),xytext=(3.09,.50),
                  fontsize=13.7,color=ink,ha='left',va='center',
                  arrowprops={'arrowstyle':'-','color':grey,'lw':.8},zorder=12))

    # Path is a visual explanation; actual planning remains in the frontend.
    base(.95,.85,np.pi/2,current=True)
    labels.append(ax.text(.03,.08,'目前底盤位姿 $b_k$',fontsize=14.0,
                          color=ink,ha='left',va='center',zorder=10))
    path=MplPath([(.95,1.28),(1.70,1.60),(2.40,2.25),(2.84,3.66)],
                 [MplPath.MOVETO,MplPath.CURVE4,MplPath.CURVE4,MplPath.CURVE4])
    ax.add_patch(PathPatch(path,fill=False,ec=accent,lw=1.25,
                           ls=(0,(4.5,3)),zorder=2))
    ax.add_patch(FancyArrowPatch((2.76,3.43),(2.85,3.67),arrowstyle='-|>',
                 color=accent,lw=1.0,mutation_scale=10,zorder=3))
    labels.append(ax.text(.03,2.08,'接近參考路徑',fontsize=12.8,
                          color=accent,ha='left',va='center',
                          bbox={'facecolor':'white','edgecolor':'none','pad':1.4},zorder=10))

    # A conventional figure key and a single short schematic caption.
    if comparison:
        fig.text(.065,.206,'圓形：底盤輪廓　　箭頭：底盤朝向　　連桿：手臂構型',
                 color=muted,fontsize=10.6,ha='left',va='center')
        fig.add_artist(plt.Line2D([.065,.94],[.181,.181],transform=fig.transFigure,
                                 color='#C4CAD1',linewidth=.7))
        fig.text(.065,.150,'C、D 均滿足可行性條件；由綜合選位成本比較優劣。',
                 color=ink,fontsize=12.8,ha='left',va='center')
        fig.text(.065,.105,r'圖示以 $J_C<J_D$ 為例，選取 C；實際選擇依計算結果決定。',
                 color=accent,fontsize=12.8,ha='left',va='center')
        fig.text(.065,.054,'評分考量路程、可操作度、伸展程度及底盤朝向；本圖為原理示意。',
                 color=muted,fontsize=10.6,ha='left',va='center')
    else:
        fig.text(.065,.097,'圓形：底盤輪廓　　箭頭：底盤朝向　　連桿：手臂構型',
                 color=ink,fontsize=11.3,ha='left',va='center')
        fig.text(.065,.052,'操作目標導引之選位原理示意；候選位姿、構型及路徑非實測結果。',
                 color=muted,fontsize=10.3,ha='left',va='center')

    fig.canvas.draw()
    renderer=fig.canvas.get_renderer()
    for text in labels:
        bounds=text.get_window_extent(renderer)
        assert bounds.x0>=-1 and bounds.y0>=-1,text.get_text()
        assert bounds.x1<=fig.bbox.x1+1 and bounds.y1<=fig.bbox.y1+1,text.get_text()
    OUT.mkdir(parents=True,exist_ok=True)
    stem='操作選位_候選比較說明版_20261129' if comparison else STEM
    for suffix in ['png','svg','pdf']:
        fig.savefig(OUT/f'{stem}.{suffix}',dpi=300,transparent=True)
    plt.close(fig)
    assert before==hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    (OUT/f'{stem}_來源.json').write_text(json.dumps({
        'source':str(SOURCE.relative_to(ROOT)),
        'source_sha256':before,
        'section':'3.5.3 可行操作區域與底盤目標選擇',
        'figure_type':'Conceptual top-view diagram; no experimental or computed candidates.',
        'candidates':{'A':'illustrative reachability failure',
                      'B':'illustrative clearance failure',
                      'C':'illustrative selected feasible pose',
                      'D':'illustrative alternative feasible pose'},
        'format':'Restrained grayscale, one blue accent, consistent thin strokes, math labels.',
        'comparison_note':('Both C and D are illustrated as feasible. Selecting C is conditional '
                           'on an explicitly stated assumed cost ordering J_C < J_D. No scores '
                           'or ordering were computed from robot data.') if comparison else None,
        'source_unchanged':True,
    },ensure_ascii=False,indent=2))
    print(OUT/f'{stem}.png')


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--comparison',action='store_true')
    main(parser.parse_args().comparison)
