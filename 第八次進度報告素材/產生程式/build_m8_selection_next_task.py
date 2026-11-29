#!/usr/bin/env python3
"""Standalone formal schematic: candidate selection with a next-task goal.

Both C and D are illustrative feasible candidates. No ranking, numerical
costs, inverse-kinematics results, or navigation results are synthesized.
The formula groups the implementation's non-route terms into J_other.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'第八次進度報告素材/第八次進度報告簡報/簡報插圖'
STEM = '操作選位_後續任務銜接_正式版_20261129'
SOURCES = [
    ROOT/'預口試論文/第三章_精簡重整版/03_ResearchMethodology.tex',
    ROOT/'evaluation/cyl_reach_map.py',
    ROOT/'evaluation/motm_b/b_d2_node.py',
]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main(include_infeasible=False):
    before = {str(p.relative_to(ROOT)):digest(p) for p in SOURCES}
    plt=M.setup_rendering()
    plt.rcParams['mathtext.fontset']='stix'
    from matplotlib.lines import Line2D
    from matplotlib.patches import Circle, Rectangle, FancyArrowPatch, PathPatch
    from matplotlib.path import Path as MplPath

    ink, muted, c_col, d_col = '#252B33','#636C77','#214D70','#858D98'
    fig=plt.figure(figsize=(10.4,7.8),dpi=240)
    fig.patch.set_alpha(0)
    ax=fig.add_axes([.025,.265,.95,.71])
    ax.set(xlim=(-.18,10.05),ylim=(-.25,7.12),aspect='equal')
    ax.axis('off')
    labels=[]

    def label(*args,**kwargs):
        t=ax.text(*args,**kwargs)
        labels.append(t)
        return t

    def annotate(*args,**kwargs):
        t=ax.annotate(*args,**kwargs)
        labels.append(t)
        return t

    def arrow(p0,p1,color,width=1.1,scale=11,zorder=4):
        ax.add_patch(FancyArrowPatch(p0,p1,arrowstyle='-|>',
                     mutation_scale=scale,lw=width,color=color,zorder=zorder,
                     shrinkA=0,shrinkB=0))

    def base(p,theta,color,current=False):
        x,y=p
        ax.add_patch(Circle((x,y),.32,fc='white',ec=color,lw=1.35,
                            ls='-' if current else (0,(4,2.5)),zorder=5))
        arrow((x-.10*np.cos(theta),y-.10*np.sin(theta)),
              (x+.23*np.cos(theta),y+.23*np.sin(theta)),color,.95,10,6)

    def cubic(points,color):
        path=MplPath(points,[MplPath.MOVETO]+[MplPath.CURVE4]*3)
        ax.add_patch(PathPatch(path,fill=False,ec=color,lw=1.35,
                               ls=(0,(5,3)),zorder=2))

    def poly(points,color):
        points=np.asarray(points,float)
        ax.plot(points[:,0],points[:,1],color=color,lw=1.35,
                ls=(0,(5,3)),solid_joinstyle='round',dash_joinstyle='round',zorder=2)

    # Furniture projection. Routes below remain outside this footprint.
    ax.add_patch(Rectangle((4.10,2.90),2.75,2.10,
                           fc='#F1F2F4',ec='#9299A1',lw=1,zorder=1))
    label(5.48,4.68,'茶几平面投影',fontsize=14.5,color=muted,
          ha='center',va='center',zorder=8)
    target=(4.55,3.85)
    ax.add_patch(Circle(target,.13,fc='white',ec=ink,lw=1.1,zorder=10))
    ax.plot(*target,marker='+',ms=8,mew=1,color=ink,zorder=11)
    annotate('視覺估測之\n操作目標',xy=target,xytext=(5.84,3.86),
             fontsize=14.0,color=ink,ha='center',va='center',linespacing=1.25,zorder=12,
             arrowprops={'arrowstyle':'-','color':muted,'lw':.8})

    current=(.90,.70)
    c=(2.95,3.85)
    d=(4.55,1.65)
    c_in,c_out=(2.95,3.10),(2.95,4.65)
    d_in,d_out=(3.80,1.65),(5.35,1.65)
    next_goal=(8.65,5.95)

    # Approaching each candidate region.
    cubic([(.90,1.02),(1.45,1.48),(2.45,2.30),c_in],c_col)
    cubic([(1.22,.70),(2.20,.70),(3.10,1.38),d_in],d_col)
    arrow((2.57,2.57),(2.73,2.80),c_col,1.0,10)
    arrow((3.17,1.27),(3.40,1.42),d_col,1.0,10)
    label(.90,2.62,r'$L_{\mathrm{in},C}$',fontsize=18,color=c_col,
          ha='left',va='center')
    label(2.33,.75,r'$L_{\mathrm{in},D}$',fontsize=18,color=d_col,
          ha='center',va='top')

    # Through-motion direction differs from the heading inside each base.
    ax.plot([c_in[0],c_out[0]],[c_in[1],c_out[1]],color=c_col,lw=1.8,zorder=3)
    ax.plot([d_in[0],d_out[0]],[d_in[1],d_out[1]],color=d_col,lw=1.8,zorder=3)
    arrow((2.95,4.35),c_out,c_col,1.3,11)
    arrow((5.02,1.65),d_out,d_col,1.3,11)
    for p,col in [(c_out,c_col),(d_out,d_col)]:
        ax.plot(*p,marker='s',ms=4.4,mfc='white',mec=col,mew=1,zorder=8)

    # Each outgoing route starts at its operation-through-segment exit.
    c_route=[c_out,(2.95,5.57),(3.32,5.95),next_goal]
    d_route=[d_out,(7.65,1.65),(7.65,5.65),next_goal]
    poly(c_route,c_col)
    poly(d_route,d_col)
    arrow((6.50,5.95),(6.85,5.95),c_col,1.05,11)
    arrow((7.65,4.20),(7.65,4.58),d_col,1.05,11)
    label(5.12,6.25,r'$L_{\mathrm{next},C}$',fontsize=18,color=c_col,
          ha='center',va='center')
    label(7.94,3.72,r'$L_{\mathrm{next},D}$',fontsize=18,color=d_col,
          ha='left',va='center')

    base(current,np.pi/2,ink,current=True)
    base(c,0,c_col)
    base(d,np.pi/2,d_col)
    label(.00,.06,'目前底盤位姿 $b_k$',fontsize=15.2,color=ink,
          ha='left',va='center',zorder=10)
    annotate('可行候選 C',xy=(2.65,3.96),xytext=(.06,4.48),
             fontsize=16.0,color=c_col,ha='left',va='center',zorder=12,
             arrowprops={'arrowstyle':'-','color':c_col,'lw':.9})
    annotate('可行候選 D',xy=(4.35,1.40),xytext=(4.03,.44),
             fontsize=16.0,color=d_col,ha='left',va='center',zorder=12,
             arrowprops={'arrowstyle':'-','color':d_col,'lw':.9})

    # Illustrative arm configurations for both feasible candidates.
    for points,col,ls in [([c,(3.25,4.40),(3.92,4.25),target],c_col,'-'),
                          ([d,(4.12,2.25),(4.83,3.05),target],d_col,'--')]:
        pts=np.asarray(points,float)
        ax.plot(pts[:,0],pts[:,1],color='white',lw=4,zorder=6)
        ax.plot(pts[:,0],pts[:,1],color=col,lw=1.7,ls=ls,zorder=7)
        ax.scatter(pts[:-1,0],pts[:-1,1],s=21,fc='white',ec=col,lw=.9,zorder=8)
    annotate(r'$q_{a,C}$',xy=(3.57,4.32),xytext=(3.64,5.28),
             fontsize=17,color=c_col,ha='center',va='center',zorder=12,
             arrowprops={'arrowstyle':'-','color':c_col,'lw':.8})
    annotate(r'$q_{a,D}$',xy=(4.46,2.60),xytext=(5.53,2.45),
             fontsize=17,color=d_col,ha='center',va='center',zorder=12,
             arrowprops={'arrowstyle':'-','color':d_col,'lw':.8})

    # The next-task marker denotes a position only: no terminal-yaw arrow.
    ax.plot(*next_goal,marker='D',ms=7,mfc='white',mec=ink,mew=1.25,zorder=12)
    annotate('下一任務目標\n抽屜操作區',xy=next_goal,xytext=(8.65,6.94),
             fontsize=15.5,color=ink,ha='center',va='center',linespacing=1.3,zorder=12,
             arrowprops={'arrowstyle':'-','color':muted,'lw':.8})

    if include_infeasible:
        # Keep the feasibility-filtering examples alongside the C/D costs.
        # These are conceptual classifications, not computed IK results.
        reject='#786F74'
        a=(1.08,5.74)
        b=(6.75,3.00)
        base(a,0,reject)
        annotate('不可行候選 A\n未滿足手臂可達條件',
                 xy=(1.08,6.06),xytext=(.02,6.95),
                 fontsize=13.5,color=ink,ha='left',va='top',linespacing=1.25,zorder=12,
                 arrowprops={'arrowstyle':'-','color':reject,'lw':.8})
        base(b,np.pi/2,reject)
        ax.add_patch(Circle(b,.46,fill=False,ec=reject,lw=.8,
                            ls=(0,(1,2)),zorder=4))
        # A short rectangular leader avoids both the target annotation and
        # the candidate-D outgoing route at x=7.65.
        ax.plot([7.10,7.32,7.32,7.23],[3.12,3.12,5.22,5.22],
                color=reject,lw=.8,zorder=10)
        label(7.23,5.55,'不可行候選 B\n底盤淨空不足',
              fontsize=13.5,color=ink,ha='right',va='top',linespacing=1.25,zorder=12)

    handles=[Line2D([0],[0],color=ink,lw=1.7,label='操作通過段'),
             Line2D([0],[0],color=ink,lw=1.2,ls='--',label='導航銜接路徑'),
             Line2D([0],[0],color=ink,marker='s',mfc='white',ms=4,
                    lw=0,label='通過段出口')]
    fig.legend(handles=handles,loc='center',bbox_to_anchor=(.5,.215),ncol=3,
               frameon=False,fontsize=11.4,handlelength=2.7,columnspacing=2.4)
    fig.text(.5,.249,'圓內箭頭：底盤朝向　　路徑箭頭：行進方向',
             fontsize=10.6,color=muted,ha='center',va='center')
    fig.add_artist(Line2D([.055,.945],[.187,.187],transform=fig.transFigure,
                          color='#C4CAD1',lw=.7))
    formula=(r'$J_j=w_d\!\left(L_{\mathrm{in},j}+L_{\mathrm{next},j}\right)'
             r'+J_{\mathrm{other},j},\qquad j\in\{C,D\}$')
    formula_text=fig.text(.5,.145,formula,fontsize=19,color=ink,
                          ha='center',va='center')
    detail=fig.text(.5,.089,
             r'$J_{\mathrm{other}}$ 包含可操作度、手臂伸展與底盤朝向成本；選取總成本較小的可行候選。',
             fontsize=11.3,color=ink,ha='center',va='center')
    note=fig.text(.5,.035,
             ('候選分類、位姿與路徑為原理示意，未計算實際成本；下一站標記僅表示位置。'
              if include_infeasible else
              '位姿、構型與路徑為原理示意，未計算候選成本；下一站標記僅表示位置。'),
             fontsize=10.1,color=muted,ha='center',va='center')

    fig.canvas.draw()
    renderer=fig.canvas.get_renderer()
    for text in labels+[formula_text,detail,note]:
        bounds=text.get_window_extent(renderer)
        assert bounds.x0>=-1 and bounds.y0>=-1,text.get_text()
        assert bounds.x1<=fig.bbox.x1+1 and bounds.y1<=fig.bbox.y1+1,text.get_text()
    # Verify that outgoing centerlines do not intersect the schematic table.
    for route in [c_route,d_route]:
        for p0,p1 in zip(route,route[1:]):
            pts=np.linspace(p0,p1,101)
            assert not np.any((pts[:,0]>=4.10)&(pts[:,0]<=6.85)&
                              (pts[:,1]>=2.90)&(pts[:,1]<=5.00))
    OUT.mkdir(parents=True,exist_ok=True)
    stem='操作選位_可行性篩選與任務銜接_正式版_20261129' if include_infeasible else STEM
    for suffix in ['png','svg','pdf']:
        fig.savefig(OUT/f'{stem}.{suffix}',dpi=300,transparent=True)
    plt.close(fig)
    after={str(p.relative_to(ROOT)):digest(p) for p in SOURCES}
    assert before==after
    (OUT/f'{stem}_來源.json').write_text(json.dumps({
        'sources_sha256':before,
        'source_locations':{'next_goal':'evaluation/motm_b/b_d2_node.py:1110',
                            'cost':'evaluation/cyl_reach_map.py:501-518'},
        'method':'Chapter 3 Section 3.5.3, cylindrical object moving grasp selection.',
        'scope':'Candidate geometry, linkage geometry, routes, and classifications are illustrative.',
        'ranking':'No cost values or candidate ranking are computed or asserted.',
        'rejected_candidates':({'A':'illustrative hand-target reachability failure',
                                'B':'illustrative base clearance failure; drawn footprint overlaps table'}
                               if include_infeasible else {}),
        'next_goal':'Position-only coarse navigation goal for the subsequent drawer task.',
        'route_cost':'Incoming route plus route from candidate through-segment exit to next goal.',
        'J_other':'Grouped manipulability, reach, ingress-heading, and travel-heading costs.',
        'source_unchanged':True,
    },ensure_ascii=False,indent=2))
    print(OUT/f'{stem}.png')


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--include-infeasible',action='store_true')
    main(parser.parse_args().include_infeasible)
