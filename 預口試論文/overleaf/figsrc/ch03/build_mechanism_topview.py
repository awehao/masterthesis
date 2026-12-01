"""Top-view schematic of the door (revolute) and drawer (prismatic) handle models, Section 3.6.

Replaces the two 3D before/after renders. Symbols follow the revolute and prismatic handle
equations: hinge p_h, axis a_h, door angle phi_0 -> phi, handle arc p_{H,0} -> p_H(phi);
slide direction a_d, opening lambda, p_{H,0} -> p_H(lambda). Geometry is illustrative
(door leaf 0.9 m, drawer opening 0.20 m, base radius 0.30 m); no measured trajectory.
"""
import numpy as np
import matplotlib.patheffects as pe
from matplotlib.patches import Arc, Circle, Polygon, Rectangle

from method_diagrams import FONT, INK, GRAY, LIGHT, OUT, arrow, line, plt, robot_plan, text

ARM_FG, ARM_BG = '#d9d9d9', INK


def rot(v, a):
    c, s = np.cos(a), np.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def arm(ax, base, tcp, bend=1.0, ghost=False):
    """Top-view arm: base mount -> elbow -> TCP, drawn as an outlined link with a small gripper."""
    base, tcp = np.asarray(base, float), np.asarray(tcp, float)
    d = tcp - base
    n = np.array([-d[1], d[0]]) / np.linalg.norm(d)
    elbow = base + .45 * d + bend * .10 * n
    pts = np.array([base, elbow, tcp])
    if ghost:
        ax.plot(pts[:, 0], pts[:, 1], color=GRAY, lw=1.0, ls=(0, (3, 2)), zorder=6)
        return
    ax.plot(pts[:, 0], pts[:, 1], color=ARM_FG, lw=4.2, solid_capstyle='round', zorder=9,
            path_effects=[pe.Stroke(linewidth=5.6, foreground=ARM_BG), pe.Normal()])
    for p in (base, elbow):
        ax.add_patch(Circle(p, .028, ec=INK, fc='white', lw=.8, zorder=10))
    u = d / np.linalg.norm(d)
    for s in (-1, 1):                                    # two fingers around the handle
        a, b = tcp - .045 * u + s * .035 * n, tcp + .02 * u + s * .035 * n
        line(ax, [a, b], lw=1.6, zorder=10)
    line(ax, [tcp - .045 * u - .035 * n, tcp - .045 * u + .035 * n], lw=1.6, zorder=10)


def handle_dot(ax, p, ghost=False):
    ax.add_patch(Circle(p, .022, ec=INK if not ghost else GRAY, fc='white' if ghost else INK,
                        lw=.9, zorder=11))


def door_panel(ax):
    hinge = np.array([0.0, 0.0])
    W, T = 0.90, 0.04
    # wall with opening [0, W]
    for x0, x1 in [(-0.55, 0.0), (W + 0.04, 1.55)]:
        ax.add_patch(Rectangle((x0, 0.0), x1 - x0, 0.10, ec=INK, fc=LIGHT, lw=.9, hatch='////', zorder=3))
    phi0, phi = 0.0, np.radians(55.0)
    leaf = lambda a: np.array([hinge, hinge + rot([W, 0.0], -a)])
    def leaf_poly(a, **kw):
        c = [hinge, hinge + rot([W, 0], -a), hinge + rot([W, T], -a), hinge + rot([0, T], -a)]
        return Polygon(c, **kw)
    ax.add_patch(leaf_poly(phi0, ec=GRAY, fc='none', lw=.9, ls=(0, (3, 2)), zorder=4))
    ax.add_patch(leaf_poly(phi, ec=INK, fc='white', lw=1.1, zorder=5))
    pH0 = np.array([0.80, -0.07])
    pH = hinge + rot(pH0 - hinge, -phi)
    # handle arc about the hinge
    r = np.linalg.norm(pH0 - hinge)
    a0, a1 = np.degrees(np.arctan2(pH[1], pH[0])), np.degrees(np.arctan2(pH0[1], pH0[0]))
    ax.add_patch(Arc(hinge, 2 * r, 2 * r, theta1=a0 + 4, theta2=a1, color=INK, lw=.9, ls=(0, (4, 2)), zorder=6))
    tip = hinge + rot([r, 0], np.radians(a0 + 1)); pre = hinge + rot([r, 0], np.radians(a0 + 6))
    arrow(ax, pre, tip, lw=.9, scale=9)
    # angle mark at the hinge
    ax.add_patch(Arc(hinge, .40, .40, theta1=-np.degrees(phi), theta2=0, color=INK, lw=.8, zorder=6))
    text(ax, .43, -.15, r'$\phi-\phi_0$', 11)
    handle_dot(ax, pH0, ghost=True); handle_dot(ax, pH)
    # bases: start (ghost) and during opening (solid), arms to the handle
    b0, b1 = np.array([1.05, -0.58]), np.array([0.80, -1.26])
    robot_plan(ax, b0, ghost=True); arm(ax, b0, pH0, ghost=True)
    robot_plan(ax, b1, yaw=np.pi / 2 + .5); arm(ax, b1, pH, bend=-1)
    arrow(ax, b0 + (b1 - b0) * .10 + [.40, 0], b0 + (b1 - b0) * .90 + [.40, 0], lw=1.0, scale=9)
    # labels
    ax.plot(*hinge, 'o', ms=4.2, color=INK, zorder=12)
    text(ax, -.16, .27, r'鉸鏈 $p_h$', 11)
    ax.add_patch(Circle((-.16, -.16), .045, ec=INK, fc='white', lw=.8, zorder=12))
    ax.plot(-.16, -.16, 'o', ms=1.6, color=INK, zorder=13)
    text(ax, -.36, -.16, r'$a_h$', 11)
    text(ax, .45, .24, r'門扇（$\phi_0$）', 11)
    text(ax, .05, -.80, r'門扇（$\phi$）', 11)
    text(ax, .86, -.20, r'$p_{H,0}$', 11, ha='left')
    text(ax, .30, -.62, r'$p_H(\phi)$', 11, ha='right')
    text(ax, 1.42, -.92, '底盤配合移動', 10.5, ha='left')


def drawer_panel(ax):
    W, D, lam = 0.80, 0.42, 0.20
    ax.add_patch(Rectangle((-.10, D + .02), W + .20, .10, ec=INK, fc=LIGHT, lw=.9, hatch='////', zorder=3))
    ax.add_patch(Rectangle((0, 0), W, D, ec=INK, fc='white', lw=1.0, zorder=3))      # cabinet carcass
    text(ax, W + .06, D - .10, '櫃體', 10.5, ha='left')
    inner = (.05, .70)
    ax.add_patch(Rectangle((inner[0], -0.00 + .01), inner[1], D - .06, ec=GRAY, fc='none', lw=.9,
                           ls=(0, (3, 2)), zorder=4))                                    # drawer, closed
    ax.add_patch(Rectangle((inner[0], -lam + .01), inner[1], D - .06, ec=INK, fc='#f4f4f4', lw=1.1,
                           zorder=5))                                                    # drawer, opened
    ax.add_patch(Rectangle((inner[0] - .02, -lam - .02), inner[1] + .04, .03, ec=INK, fc=LIGHT, lw=1.0, zorder=6))
    pH0 = np.array([W / 2, -.06]); pH = pH0 + np.array([0, -lam])
    for p, g in [(pH0, True), (pH, False)]:
        line(ax, [p + [-.09, 0], p + [.09, 0]], lw=2.2 if not g else 1.2, color=INK if not g else GRAY, zorder=7)
        handle_dot(ax, p, ghost=g)
    # slide direction and opening
    arrow(ax, (W + .14, .05), (W + .14, -.27), lw=1.0, scale=9)
    text(ax, W + .23, -.11, r'$a_d$', 11, ha='left')
    xd = -.14
    line(ax, [(xd, .01), (xd, -lam + .01)], lw=.8)
    for y in (.01, -lam + .01):
        line(ax, [(xd - .03, y), (xd + .03, y)], lw=.8)
    line(ax, [(xd + .03, .01), (inner[0], .01)], lw=.5, color=GRAY, ls=':')
    line(ax, [(xd + .03, -lam + .01), (inner[0], -lam + .01)], lw=.5, color=GRAY, ls=':')
    text(ax, xd - .08, -lam / 2 + .01, r'$\lambda$', 12)
    text(ax, pH0[0] + .12, pH0[1] + .02, r'$p_{H,0}$', 11, ha='left')
    text(ax, pH[0] + .12, pH[1] - .03, r'$p_H(\lambda)$', 11, ha='left')
    b0, b1 = np.array([.66, -.86]), np.array([.66, -.86 - lam])
    robot_plan(ax, b0, ghost=True); arm(ax, b0, pH0, ghost=True)
    robot_plan(ax, b1, yaw=np.pi / 2 + .35); arm(ax, b1, pH, bend=1)
    arrow(ax, (b0[0] + .40, b0[1] - .02), (b1[0] + .40, b1[1] - .02), lw=1.0, scale=9)
    text(ax, b0[0] + .47, (b0[1] + b1[1]) / 2 - .01, '底盤配合移動', 10.5, ha='left')


def main():
    fig = plt.figure(figsize=(7.4, 3.6))
    axa = fig.add_axes([.01, .11, .50, .88]); axb = fig.add_axes([.53, .11, .46, .88])
    for ax, xl, yl in [(axa, (-.60, 2.25), (-1.60, .40)), (axb, (-.36, 1.80), (-1.40, .60))]:
        ax.set(xlim=xl, ylim=yl); ax.set_aspect('equal'); ax.set_axis_off(); ax.set_anchor('S')
    door_panel(axa); drawer_panel(axb)
    fig.text(.26, .035, '(a) 門扇：把手繞鉸鏈轉動', fontproperties=FONT, fontsize=11.5, ha='center')
    fig.text(.76, .035, '(b) 抽屜：把手沿滑軌平移', fontproperties=FONT, fontsize=11.5, ha='center')
    for ext in ('png', 'pdf'):
        fig.savefig(OUT / f'mechanism_operation_topview.{ext}', dpi=260, bbox_inches='tight',
                    pad_inches=.04, facecolor='white')
    plt.close(fig)
    print(OUT / 'mechanism_operation_topview.png')


if __name__ == '__main__':
    main()
