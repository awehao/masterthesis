#!/usr/bin/env python3
"""Standalone three-panel moving-approach reference-generation diagram.

Body/link geometry and the three poses are manually drawn schematics. They
are neither robot FK/IK results nor measured trajectories. All panels share
the same world target and furniture, while the base moves forward.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
import build_m8_method_slides as M


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'第八次進度報告素材/第八次進度報告簡報/簡報插圖'
STEM = '底盤與手臂_移動中接近_原理示意_20261129'
SOURCES = [
    ROOT/'預口試論文/第三章_精簡重整版/03_ResearchMethodology.tex',
    ROOT/'evaluation/door_pick_ctrl.py',
]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    before={str(p.relative_to(ROOT)):digest(p) for p in SOURCES}
    plt=M.setup_rendering()
    plt.rcParams['mathtext.fontset']='stix'
    from matplotlib.lines import Line2D
    from matplotlib.patches import Circle, Rectangle, FancyArrowPatch

    ink, grey, blue = '#252B33','#818A95','#214D70'
    fig=plt.figure(figsize=(12.8,4.05),dpi=240)
    fig.patch.set_alpha(0)
    titles=['(a)  讀取目前構型','(b)  底盤前進與平滑展臂','(c)  末端接近目標']
    bottom_labels=[r'起點：目前構型 $q_{a,0}$',
                   r'展臂參考 $q_a^{\mathrm{exp}}$，$\beta:0\rightarrow1$',
                   r'末端參考 $p_E^d$，$\gamma:0\rightarrow1$']
    base_x=[.77,1.62,2.56]
    arms=[[(.77,.91),(.62,1.79),(1.16,2.10),(1.02,1.55)],
          [(1.62,.91),(1.77,1.76),(2.53,2.10),(2.98,1.97)],
          [(2.56,.91),(2.74,1.76),(3.43,2.11),(3.94,1.77)]]
    target=np.array([4.12,1.77])
    annotations=[]

    for j in range(3):
        left=.012+j*.3315
        fig.text(left+.155,.945,titles[j],ha='center',va='center',
                 fontsize=15.6,color=ink)
        ax=fig.add_axes([left,.285,.311,.575])
        ax.set(xlim=(-.10,4.98),ylim=(-.20,2.66),aspect='equal')
        ax.axis('off')
        # Identical world floor, table, object, and target in all panels.
        ax.plot([.05,4.86],[.02,.02],color='#A3AAB2',lw=.7,zorder=0)
        ax.add_patch(Rectangle((3.57,1.39),1.12,.11,fc='#E8EBEF',ec=grey,lw=.9,zorder=1))
        for x in [3.67,4.51]:
            ax.add_patch(Rectangle((x,.02),.065,1.37,fc='#EEF0F3',ec=grey,lw=.8,zorder=1))
        ax.add_patch(Rectangle((4.01,1.50),.22,.54,fc='#E2E6EA',ec=ink,lw=.85,zorder=3))
        ax.plot(*target,marker='+',ms=7.0,mew=1,color=blue,zorder=11)
        ax.plot([target[0],target[0]],[2.10,2.29],color=grey,lw=.7,zorder=3)
        annotations.append(ax.text(4.12,2.39,'目標',ha='center',va='center',
                                   fontsize=11.1,color=ink))

        # Generic mobile manipulator body: schematic proportions only.
        bx=base_x[j]
        ax.add_patch(Rectangle((bx-.45,.17),.90,.34,
                               fc='#F0F3F6',ec=ink,lw=1,zorder=3))
        for x in [bx-.27,bx+.27]:
            ax.add_patch(Circle((x,.14),.115,fc='white',ec=ink,lw=.9,zorder=4))
        ax.add_patch(Rectangle((bx-.11,.51),.22,.40,
                               fc='#E4E8ED',ec=ink,lw=.9,zorder=3))
        ax.add_patch(FancyArrowPatch((bx-.38,-.13),(bx+.48,-.13),
                     arrowstyle='-|>',mutation_scale=10,lw=1.15,color=blue,zorder=5))

        pts=np.asarray(arms[j],float)
        ax.plot(pts[:,0],pts[:,1],color='white',lw=4.4,zorder=4)
        ax.plot(pts[:,0],pts[:,1],color=ink,lw=2.1,zorder=5)
        ax.scatter(pts[:,0],pts[:,1],s=24,fc='white',ec=ink,lw=1,zorder=6)
        wrist=pts[-1]
        # Parallel gripper fingers. TCP lies between the fingers, forward
        # of the wrist. The side-view projection simplifies six arm joints.
        ax.plot([wrist[0],wrist[0]],[wrist[1]-.16,wrist[1]+.16],
                color=ink,lw=1.2,zorder=7)
        for sg in [-1,1]:
            ax.plot([wrist[0],wrist[0]+.30],
                    [wrist[1]+sg*.16,wrist[1]+sg*.16],color=ink,lw=1.2,zorder=7)
        tcp=wrist+np.array([.18,0.0])
        ax.plot(*tcp,marker='o',ms=3.5,mfc='white',mec=blue,mew=1,zorder=10)

        # Illustrate the transition to the same world-fixed grasp line.
        if j==1:
            ax.add_patch(FancyArrowPatch(tuple(tcp+.10),
                         (3.59,1.91),connectionstyle='arc3,rad=-.17',
                         arrowstyle='-|>',mutation_scale=10,lw=1,
                         linestyle=(0,(3,2.5)),color=blue,zorder=9))
        if j==2:
            ax.plot([3.40,4.33],[1.77,1.77],color=blue,lw=1.15,
                    ls=(0,(4,2.5)),zorder=8)
            ax.add_patch(FancyArrowPatch((3.45,1.77),(3.78,1.77),
                         arrowstyle='-|>',mutation_scale=10,lw=1,color=blue,zorder=9))
        fig.text(left+.155,.222,bottom_labels[j],ha='center',va='center',
                 fontsize=13.3,color=blue)

    for x in [.331,.6625]:
        fig.add_artist(Line2D([x,x],[.20,.86],transform=fig.transFigure,
                              color='#D0D5DB',lw=.7))
    footer=fig.text(.5,.122,
             '底盤沿導航參考前進；手臂參考使用同時刻的底盤構型，並由全身 MPC 逐拍求解控制命令。',
             ha='center',va='center',fontsize=12.1,color=ink)
    note=fig.text(.5,.048,
             '以圓柱接近為例；連桿與構型為簡化示意，非實測軌跡；抓取構型由當次操作選位求得。',
             ha='center',va='center',fontsize=10.6,color='#636C77')
    fig.canvas.draw()
    renderer=fig.canvas.get_renderer()
    for t in annotations+[footer,note]+fig.texts[:-2]:
        b=t.get_window_extent(renderer)
        assert b.x0>=-1 and b.y0>=-1,t.get_text()
        assert b.x1<=fig.bbox.x1+1 and b.y1<=fig.bbox.y1+1,t.get_text()
    # The static scene/target is unchanged between panels; base advances.
    assert base_x[0]<base_x[1]<base_x[2]
    assert np.allclose(np.asarray(arms[-1])[-1]+[.18,0],target)
    OUT.mkdir(parents=True,exist_ok=True)
    for suffix in ['png','svg','pdf']:
        fig.savefig(OUT/f'{STEM}.{suffix}',dpi=300,transparent=True)
    plt.close(fig)
    assert before=={str(p.relative_to(ROOT)):digest(p) for p in SOURCES}
    (OUT/f'{STEM}_來源.json').write_text(json.dumps({
        'sources_sha256':before,
        'source_locations':{
            'reference_equations':'03_ResearchMethodology.tex, Section 3.5.4',
            'initial_and_selected_configuration':'evaluation/door_pick_ctrl.py:499-500',
            'reference_generation':'evaluation/door_pick_ctrl.py:318-357',
            'MPC_reference_and_posture_guidance':'evaluation/door_pick_ctrl.py:824-843',
        },
        'panels':['Current configuration','Base motion and smooth unfolding',
                  'End effector approaches target'],
        'display_labels':{'target':'目標','last_panel':'末端接近目標'},
        'target':'Identical world position in all three panels.',
        'scope':'Manually drawn reference-generation schematic; not measured, FK, or IK output.',
        'six_axis_arm':'Arm links/joints simplified in side-view projection.',
        'MPC':'Reference poses and posture guidance; actual commands solved online.',
        'source_unchanged':True,
    },ensure_ascii=False,indent=2))
    print(OUT/f'{STEM}.png')


if __name__=='__main__':
    main()
