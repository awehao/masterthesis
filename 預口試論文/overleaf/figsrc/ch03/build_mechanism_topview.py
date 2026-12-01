"""Top-view schematic of the door (revolute) and drawer (prismatic) handle models, Section 3.6.

Replaces the two 3D before/after renders. Symbols follow the revolute and prismatic handle
equations (hinge p_h, axis a_h, door angle phi_0 -> phi, handle arc p_{H,0} -> p_H(phi);
slide direction a_d, opening lambda, p_{H,0} -> p_H(lambda)).

Geometry follows the actual setup, not an invented layout:
  * door: src/my_omnibot_description/config/door_local_v3.yaml (hinge at origin, wall along x,
    robot on -y side, leaf 0.95 m pulled toward the robot, handle 0.80 m from hinge, 0.04 m standoff);
  * drawer: scene drawer pose, cabinet footprint and pull direction of the residential scene;
  * base poses: one completed residential record (door: grasp -> 85 deg release, sampled every 0.5 s;
    drawer: grasp -> 0.20 m opening). Numbers are copied below so the figure does not need the run logs.
Arm mount: 0.11 m ahead of the base centre (arm_base_joint in evaluation/models/omni_bot_manip.urdf).
"""
import numpy as np
import matplotlib.patheffects as pe
from matplotlib.patches import Arc, Circle, Polygon, Rectangle

from method_diagrams import FONT, INK, GRAY, LIGHT, OUT, arrow, line, plt, robot_plan, text

ARM_FG = '#d9d9d9'
MOUNT = 0.11

# (x, y, yaw_deg, door_deg) in the door frame, from grasp (door 0 deg) to release (door 85 deg)
DOOR_PATH = [(0.696, -0.513, 90.1, 0.0), (0.638, -0.57, 87.9, 6.7), (0.521, -0.66, 82.5, 18.9),
             (0.397, -0.73, 77.4, 30.1), (0.266, -0.785, 72.9, 40.5), (0.129, -0.827, 69.4, 51.0),
             (-0.005, -0.854, 66.7, 60.0), (-0.121, -0.88, 64.1, 66.3), (-0.173, -0.866, 61.8, 70.9),
             (-0.213, -0.853, 59.9, 74.1), (-0.241, -0.841, 58.3, 76.4), (-0.262, -0.831, 56.7, 78.0),
             (-0.28, -0.822, 55.0, 79.3), (-0.297, -0.812, 52.8, 80.5), (-0.312, -0.802, 50.8, 81.6),
             (-0.326, -0.794, 49.3, 82.6), (-0.339, -0.787, 48.2, 83.5), (-0.351, -0.783, 47.6, 84.5),
             (-0.359, -0.78, 47.4, 85.0)]
# drawer, world frame: front face x = -4.605, cabinet y in [10.0, 10.6], pull direction +x
DR_FRONT_X, DR_CENTRE_Y = -4.605, 10.30
DR_HANDLE_Y = 10.3407
DR_BASE = [(-3.910, 10.285, -178.0), (-3.710, 10.293, -178.0)]   # grasp, after 0.20 m opening
DR_OPEN = 0.20


def rot(v, a):
    c, s = np.cos(a), np.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def mount(b, yaw):
    return np.asarray(b, float) + MOUNT * np.array([np.cos(yaw), np.sin(yaw)])


def arm(ax, start, tcp, bend=1.0, ghost=False):
    start, tcp = np.asarray(start, float), np.asarray(tcp, float)
    d = tcp - start
    n = np.array([-d[1], d[0]]) / np.linalg.norm(d)
    elbow = start + .45 * d + bend * .07 * n
    pts = np.array([start, elbow, tcp])
    if ghost:
        ax.plot(pts[:, 0], pts[:, 1], color=GRAY, lw=1.0, ls=(0, (3, 2)), zorder=6)
        return
    ax.plot(pts[:, 0], pts[:, 1], color=ARM_FG, lw=4.0, solid_capstyle='round', zorder=9,
            path_effects=[pe.Stroke(linewidth=5.4, foreground=INK), pe.Normal()])
    for p in (start, elbow):
        ax.add_patch(Circle(p, .024, ec=INK, fc='white', lw=.8, zorder=10))


def ghost_base(ax, p, r=.30):
    ax.add_patch(Circle(p, r, ec=GRAY, fc='none', lw=1.1, ls=(0, (4, 2.5)), zorder=7))


def handle_dot(ax, p, ghost=False):
    ax.add_patch(Circle(p, .022, ec=GRAY if ghost else INK, fc='white' if ghost else INK, lw=.9, zorder=11))


def door_panel(ax):
    Lf, T, Hd, So = 0.95, 0.04, 0.80, 0.04
    u = lambda q: np.array([np.cos(q), -np.sin(q)])
    n = lambda q: np.array([-np.sin(q), -np.cos(q)])                    # robot-side normal
    for x0, x1 in [(-1.05, -0.015), (1.00, 1.45)]:
        ax.add_patch(Rectangle((x0, 0.0), x1 - x0, 0.12, ec=INK, fc=LIGHT, lw=.9, hatch='////', zorder=3))

    def leaf(q, **kw):
        return Polygon([np.zeros(2), Lf * u(q), Lf * u(q) - T * n(q), -T * n(q)], **kw)

    q0, q1 = 0.0, np.radians(85.0)
    ax.add_patch(leaf(q0, ec=GRAY, fc='none', lw=.9, ls=(0, (3, 2)), zorder=4))
    ax.add_patch(leaf(q1, ec=INK, fc='white', lw=1.1, zorder=5))
    pH = lambda q: Hd * u(q) + So * n(q)
    r = np.linalg.norm(pH(0))
    ang = lambda p: np.degrees(np.arctan2(p[1], p[0]))
    ax.add_patch(Arc((0, 0), 2 * r, 2 * r, theta1=ang(pH(q1)) + 4, theta2=ang(pH(q0)), color=INK, lw=.9,
                     ls=(0, (4, 2)), zorder=6))
    arrow(ax, rot([r, 0], np.radians(ang(pH(q1)) + 7)), rot([r, 0], np.radians(ang(pH(q1)) + 1.5)), lw=.9, scale=9)
    ax.add_patch(Arc((0, 0), .36, .36, theta1=-85, theta2=0, color=INK, lw=.8, zorder=6))
    text(ax, .30, -.22, r'$\phi-\phi_0$', 11, ha='left')
    handle_dot(ax, pH(q0), ghost=True); handle_dot(ax, pH(q1))
    P = np.array(DOOR_PATH)
    ax.plot(P[:, 0], P[:, 1], color='#7a7a7a', lw=1.3, ls=(0, (1, 1.4)), zorder=7)
    b0, b1 = P[0], P[-1]
    ghost_base(ax, b0[:2]); arm(ax, mount(b0[:2], np.radians(b0[2])), pH(q0), ghost=True)
    robot_plan(ax, b1[:2], yaw=np.radians(b1[2])); arm(ax, mount(b1[:2], np.radians(b1[2])), pH(q1), bend=1)
    arrow(ax, P[3, :2], (P[3, :2] + P[4, :2]) / 2, lw=1.0, scale=8).set_color('#7a7a7a')   # base travel
    ax.plot(*np.zeros(2), 'o', ms=4.2, color=INK, zorder=12)
    text(ax, -.30, .27, r'鉸鏈 $p_h$', 11)
    ax.add_patch(Circle((-.13, -.12), .04, ec=INK, fc='white', lw=.8, zorder=12))
    for sx in (-1, 1):                                                   # ⊗: positive door angle is clockwise in top view, so a_h points into the page
        line(ax, [(-.13 - .028, -.12 - .028 * sx), (-.13 + .028, -.12 + .028 * sx)], lw=.8, zorder=13)
    text(ax, -.30, -.12, r'$a_h$', 11)
    text(ax, .50, .27, r'門扇（$\phi_0$）', 11)
    text(ax, -.03, -.40, r'門扇（$\phi$）', 11, ha='right')
    text(ax, .86, -.12, r'$p_{H,0}$', 11, ha='left')
    text(ax, .14, -.91, r'$p_H(\phi)$', 11, ha='left')
    text(ax, .50, -.99, '底盤路徑', 10.5, ha='left', color='#555555')
    text(ax, .45, -.44, '把手圓弧', 10.5, rotation=-52)


def drawer_panel(ax):
    # drawing frame: x = lateral (world y - centre), y = -(world x - front); a_d points to -y
    to_fig = lambda X, Y: np.array([Y - DR_CENTRE_Y, -(X - DR_FRONT_X)])
    W, D = 0.60, 0.375
    ax.add_patch(Rectangle((-W / 2 - .08, D), W + .16, .10, ec=INK, fc=LIGHT, lw=.9, hatch='////', zorder=3))
    ax.add_patch(Rectangle((-W / 2, 0), W, D, ec=INK, fc='white', lw=1.0, zorder=3))
    text(ax, W / 2 + .05, D - .07, '櫃體', 10.5, ha='left')
    bw, bd = 0.50, 0.30
    ax.add_patch(Rectangle((-bw / 2, .01), bw, bd, ec=GRAY, fc='none', lw=.9, ls=(0, (3, 2)), zorder=4))
    ax.add_patch(Rectangle((-bw / 2, .01 - DR_OPEN), bw, bd, ec=INK, fc='#f4f4f4', lw=1.1, zorder=5))
    ax.add_patch(Rectangle((-bw / 2 - .02, -DR_OPEN - .015), bw + .04, .025, ec=INK, fc=LIGHT, lw=1.0, zorder=6))
    hx = DR_HANDLE_Y - DR_CENTRE_Y
    pH0, pH = np.array([hx, -.04]), np.array([hx, -.04 - DR_OPEN])
    for p, g in [(pH0, True), (pH, False)]:
        line(ax, [p + [-.10, 0], p + [.10, 0]], lw=1.2 if g else 2.2, color=GRAY if g else INK, zorder=7)
        handle_dot(ax, p, ghost=g)
    arrow(ax, (W / 2 + .24, .02), (W / 2 + .24, -.30), lw=1.0, scale=9)
    text(ax, W / 2 + .31, -.14, r'$a_d$', 11, ha='left')
    xd = -W / 2 - .12
    line(ax, [(xd, .01), (xd, .01 - DR_OPEN)], lw=.8)
    for y in (.01, .01 - DR_OPEN):
        line(ax, [(xd - .03, y), (xd + .03, y)], lw=.8)
        line(ax, [(xd + .03, y), (-bw / 2, y)], lw=.5, color=GRAY, ls=':')
    text(ax, xd - .09, .01 - DR_OPEN / 2, r'$\lambda$', 12)
    text(ax, pH0[0], pH0[1] + .10, r'$p_{H,0}$', 11)
    text(ax, pH[0] + .13, pH[1] - .03, r'$p_H(\lambda)$', 11, ha='left')
    # world heading (cos yaw, sin yaw) in drawing axes: x_fig = sin yaw, y_fig = -cos yaw
    base = [(to_fig(X, Y), np.arctan2(-np.cos(np.radians(yaw)), np.sin(np.radians(yaw)))) for X, Y, yaw in DR_BASE]
    (b0, y0), (b1, y1) = base
    ghost_base(ax, b0); arm(ax, mount(b0, y0), pH0, ghost=True)
    robot_plan(ax, b1, yaw=y1); arm(ax, mount(b1, y1), pH, bend=1)
    arrow(ax, (b0[0] + .40, b0[1]), (b1[0] + .40, b1[1]), lw=1.0, scale=9)
    text(ax, b0[0] + .47, (b0[1] + b1[1]) / 2, '底盤後退', 10.5, ha='left')


def main():
    fig = plt.figure(figsize=(7.4, 3.5))
    axa = fig.add_axes([.0, .11, .57, .88]); axb = fig.add_axes([.59, .11, .41, .88])
    for ax, xl, yl in [(axa, (-1.08, 1.48), (-1.32, .42)), (axb, (-.58, 1.02), (-1.32, .56))]:
        ax.set(xlim=xl, ylim=yl); ax.set_aspect('equal'); ax.set_axis_off(); ax.set_anchor('S')
    door_panel(axa); drawer_panel(axb)
    fig.text(.285, .035, '(a) 門扇：底盤隨開門移向鉸鏈側', fontproperties=FONT, fontsize=11.5, ha='center')
    fig.text(.795, .035, '(b) 抽屜：底盤沿滑軌後退', fontproperties=FONT, fontsize=11.5, ha='center')
    for ext in ('png', 'pdf'):
        fig.savefig(OUT / f'mechanism_operation_topview.{ext}', dpi=260, bbox_inches='tight',
                    pad_inches=.04, facecolor='white')
    plt.close(fig)
    print(OUT / 'mechanism_operation_topview.png')


if __name__ == '__main__':
    main()
