#!/usr/bin/env python3
"""D2 同鏈乾跑重播影片（假世界運動學＋合成觀察；不是 Isaac 物理、也不是 Isaac 重播）。
左＝俯視（牆、底盤、手臂各連桿、門扇依紀錄門角轉動）；右＝斜視 3D 整機＋門扇。資料＝results/motm_direct/d2/<run>_d2w.npz 的逐步狀態列與事件。
    python3 make_d2_replay_video.py <run 前綴路徑> OUT.mp4 [t0]"""
import json, math, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.animation import FFMpegWriter
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import door_exit_ctrl as XE   # noqa: E402
K = XE.K
for fn in ('Noto Sans CJK TC', 'Noto Sans CJK JP', 'AR PL UMing TW'):
    if any(fn in f.name for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = fn
        break
plt.rcParams['axes.unicode_minus'] = False

PFX, OUT = sys.argv[1], sys.argv[2]
T0 = float(sys.argv[3]) if len(sys.argv) > 3 else None
z = np.load(PFX + '_d2w.npz', allow_pickle=True)
m = json.load(open(PFX + '_d2w.json'))
R, cols = z['rows'], list(z['cols'])
scene = json.load(open(os.path.join(HERE, 'experiments', os.environ.get('M8_SCENE_REG', '20261112_m8_house_scene.json'))))
ev = [(e['t'], e['what']) for e in m['events']]
t_take = next((t for t, w in ev if w == 'd2_takeover'), None)
t_bind = next((t for t, w in ev if w == 'bind_committed'), None)
t_app = next((t for t, w in ev if w == 'app_start'), None)
t_rel = next((t for t, w in ev if w == 'release_committed'), None)
t_drv = next((t for t, w in ev if w == 'pass_phase' and False), None)
t_end = next((t for t, w in ev if w in ('settled_verified', 'world_end')), float(R[-1, 0]))
Th = np.asarray(m['T_true'], float)
LEAF_W, LEAF_H = 0.95, 2.0
LINKS = ['link_base', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6', 'link_eef', 'link_tcp']
BASE_L, BASE_W, BASE_H = 0.50, 0.45, 0.30
t_start = T0 if T0 is not None else (max(0.0, (t_take or 0.0) - 1.0) if t_app is not None else max(0.0, (t_take or 0.0) - 8.0))
idx = [i for i in range(len(R)) if t_start <= R[i, 0] <= t_end + 0.5 and int(round(R[i, 0] * 100)) % 10 == 0]
trail = []
_SN = PFX + '_stub.npz'
CYL = np.load(_SN)['rows'] if (os.path.exists(_SN) and np.load(_SN)['rows'].shape[1] >= 21) else None   # 替身圓柱（x,y,z,夾住）＝倒數四欄
DRAWER = os.environ.get('D2_DRAWER', '0') == '1'
if DRAWER:
    import drawer_scene as DRS                                           # noqa: E402
WALK = json.load(open(os.path.join(os.path.dirname(HERE), scene['obstacles']['path']))) if os.environ.get('D2_WALKERS') == '1' else None
if WALK is not None:
    import walkers as WK                                                 # noqa: E402
XL = [float(x) for x in os.environ.get('VIDEO_XLIM', '-0.9,2.1').split(',')]; YL = [float(x) for x in os.environ.get('VIDEO_YLIM', '-1.9,0.9').split(',')]


# 12/20 VIDEO_MISSION=1：完整住宅任務的段落名（依 mission_score 同一組事件切段）＋任務時間（從交權起算）＋目前取物段落；未設＝原標示
_EV_FULL = m['events']
_bins = [e['t'] for e in _EV_FULL if e['what'] == 'pick_binned']
_first = lambda w, after=-1e9: next((e['t'] for e in _EV_FULL if e['what'] == w and e['t'] > after), None)   # noqa: E731
_T0M = _first('d2_takeover') or _first('d2_prepare')
_MS = [(_T0M, '開門'), (_first('pass_start'), '穿門 → 開往茶几 → 移動中夾圓柱 → 放盒'),
       (_bins[0] if _bins else None, '開往抽屜 → 開抽屜 → 夾筆 → 放盒'), (_bins[1] if len(_bins) > 1 else None, '關抽屜'),
       (_first('pick_dr_closed'), '回程：推門穿過 → 關門'), (_first('pick_door_closed'), '回起點')]
_PH = [(e['t'], str(e.get('phase') or e.get('to') or '')) for e in _EV_FULL if e['what'] in ('pick_phase', 'pass_phase')]


def mission_txt(t):
    lab = next((txt for t_, txt in reversed(_MS) if t_ is not None and t >= t_), '準備')
    ph = next((p for t_, p in reversed(_PH) if t >= t_), '')
    tm = '' if _T0M is None else '   任務時間 %.1f s' % max(0.0, t - _T0M)
    return '%s%s%s' % (lab, ('（%s）' % ph) if ph else '', tm)


def stage_txt(t):
    if os.environ.get('VIDEO_MISSION') == '1':
        return mission_txt(t)
    if DRAWER:
        e_ = lambda w: next((t_ for t_, w_ in ev if w_ == w), None)   # noqa: E731
        for w, txt in (('pick_lifted', '單一控制器：夾到筆、收臂持物返回'), ('pick_dr_observing', '單一控制器：俯視偵測筆 → 移動夾筆'), ('pick_dr_released', '單一控制器：放手退出 → 關節空間轉到俯視'),
                       ('drawer_attach_committed', '單一控制器：全身拉開抽屜 0.20 m'), ('pick_dr_start', '單一控制器：接近把手 → 閉爪'), ('release_committed', '單一控制器：放手→退出→收臂→穿門→前往抽屜')):
            if e_(w) is not None and t >= e_(w):
                return txt
    t_pk = next((t_ for t_, w_ in ev if w_ == 'pick_start'), None); t_lf = next((t_ for t_, w_ in ev if w_ == 'pick_lifted'), None)
    if t_lf is not None and t >= t_lf:
        return '單一控制器：持物返回起點（經開著的門）'
    if t_pk is not None and t >= t_pk:
        return '單一控制器：接近→夾取茶几圓柱體→抬升確認'
    if t_rel is not None and t >= t_rel:
        return '單一控制器：放手→退出→收臂→穿門→前往茶几'
    if t_app is not None:
        if t < t_app:
            return '單一控制器：導航（手臂保持）'
        if t_bind is None or t < t_bind:
            return '單一控制器：接近→插入→閉爪→確認'
        return '單一控制器：開門（閉鏈列）'
    if t_take is None or t < t_take:
        return '導航接近（共同核心 gmpc_wb，手臂保持）'
    if t_bind is None or t < t_bind:
        return 'W-GMPC 接近→插入→閉爪→確認（底盤＋手臂同一求解）'
    return '開門（全身 QP＋閉鏈列：機構約束追蹤）'


def leaf_pts(phi):
    c, s = math.cos(-phi), math.sin(-phi)
    return np.array([[0.0, 0.0], [c * LEAF_W, s * LEAF_W]])


fig = plt.figure(figsize=(14, 7), dpi=100)
writer = FFMpegWriter(fps=10, bitrate=3000)
with writer.saving(fig, OUT, dpi=100):
    for i in idx:
        fig.clf()
        t = float(R[i, 0]); q9 = R[i, 1:10]; phi = float(R[i, cols.index('phi')])
        P = np.array([K.fk(q9, n)[:3, 3] for n in LINKS])
        trail.append(q9[:2].copy())
        ax = fig.add_subplot(1, 2, 1)
        for w in scene['walls'] + scene.get('furniture', []):
            cx, cy, _ = w['c']; sx, sy, _ = w['s']
            ax.add_patch(plt.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, color='0.75', zorder=1))
        lp = leaf_pts(phi)
        ax.plot(lp[:, 0], lp[:, 1], color='saddlebrown', lw=5, zorder=3)
        hc, hs = math.cos(-phi), math.sin(-phi)
        hx = np.array([[hc, -hs], [hs, hc]]) @ Th[:2, 3]
        ax.plot(hx[0], hx[1], 'o', color='gold', ms=8, zorder=4)
        tr = np.array(trail)
        ax.plot(tr[:, 0], tr[:, 1], color='tab:blue', lw=1, alpha=0.5)
        c_, s_ = math.cos(q9[2]), math.sin(q9[2])
        corners = np.array([[BASE_L / 2, BASE_W / 2], [-BASE_L / 2, BASE_W / 2], [-BASE_L / 2, -BASE_W / 2], [BASE_L / 2, -BASE_W / 2], [BASE_L / 2, BASE_W / 2]])
        bc = corners @ np.array([[c_, s_], [-s_, c_]]) + q9[:2]
        ax.fill(bc[:, 0], bc[:, 1], color='tab:blue', alpha=0.35, zorder=2)
        ax.plot(P[:, 0], P[:, 1], '-o', color='tab:red', ms=3, lw=2, zorder=5)
        dq_ = 0.0
        if CYL is not None and DRAWER:
            ic = int(np.searchsorted(CYL[:, 0], t)); ic = min(ic, len(CYL) - 1); dq_ = float(CYL[ic, -1])
        if DRAWER:
            for nm_, c3, R3, h3 in DRS.shapes(dq_):
                cr = np.array([[sx_ * h3[0], sy_ * h3[1]] for sx_, sy_ in ((1, 1), (-1, 1), (-1, -1), (1, -1), (1, 1))]) @ R3[:2, :2].T + c3[:2]
                ax.fill(cr[:, 0], cr[:, 1], color='peru' if 'body' in nm_ or 'post' in nm_ else '0.55', alpha=0.8, zorder=2)
        if WALK is not None:
            for w_ in WALK['walkers']:
                pw_ = WK.walker_pos(w_, t); ax.add_patch(plt.Circle((pw_[0], pw_[1]), w_['radius'], color='purple', alpha=0.6, zorder=6))
        if CYL is not None and DRAWER:
            cp = CYL[ic, -5:-2]; att = CYL[ic, -2] > 0.5
            ax.add_patch(plt.Rectangle((cp[0] - 0.015, cp[1] - 0.07), 0.03, 0.14, color='tab:green' if att else 'tab:purple', zorder=6))
        elif CYL is not None:
            ic = int(np.searchsorted(CYL[:, 0], t)); ic = min(ic, len(CYL) - 1); cp = CYL[ic, -4:-1]; att = CYL[ic, -1] > 0.5
            ax.add_patch(plt.Circle((cp[0], cp[1]), 0.04, color='tab:green' if att else 'tab:purple', zorder=6))
        if os.environ.get('VIDEO_TOP_FOLLOW') == '1':
            ax.set_xlim(q9[0] - 2.5, q9[0] + 2.5); ax.set_ylim(q9[1] - 2.0, q9[1] + 2.0)
        else:
            ax.set_xlim(*XL); ax.set_ylim(*YL)
        ax.set_aspect('equal')
        ax.set_title('俯視'); ax.grid(alpha=0.3)
        ax3 = fig.add_subplot(1, 2, 2, projection='3d')
        bz = np.array([[x, y, zz] for zz in (0.0, BASE_H) for x, y in corners[:4]])
        bw = np.r_[bc[:4], bc[:4]]
        for a_, b_ in [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]:
            ax3.plot([bw[a_, 0], bw[b_, 0]], [bw[a_, 1], bw[b_, 1]], [bz[a_, 2], bz[b_, 2]], color='tab:blue', lw=1)
        ax3.plot(P[:, 0], P[:, 1], P[:, 2], '-o', color='tab:red', ms=3, lw=3)
        if DRAWER:
            for nm_, c3, R3, h3 in DRS.shapes(dq_):
                V = np.array([[a * h3[0], b * h3[1], cc * h3[2]] for a in (-1, 1) for b in (-1, 1) for cc in (-1, 1)]) @ R3.T + c3
                for a_, b_ in [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)]:
                    ax3.plot(*zip(V[a_], V[b_]), color='saddlebrown' if 'body' in nm_ or 'post' in nm_ else '0.5', lw=0.8)
            if CYL is not None:
                ax3.plot([cp[0], cp[0]], [cp[1] - 0.07, cp[1] + 0.07], [cp[2], cp[2]], color='tab:green' if att else 'tab:purple', lw=5)
        L = lp
        ax3.plot_surface(np.array([[L[0, 0], L[1, 0]], [L[0, 0], L[1, 0]]]), np.array([[L[0, 1], L[1, 1]], [L[0, 1], L[1, 1]]]), np.array([[0, 0], [LEAF_H, LEAF_H]]), color='peru', alpha=0.45)
        ax3.scatter([hx[0]], [hx[1]], [Th[2, 3]], color='gold', s=40)
        if os.environ.get('VIDEO_FOLLOW') == '1':
            ax3.set_xlim(q9[0] - 1.2, q9[0] + 1.2); ax3.set_ylim(q9[1] - 1.2, q9[1] + 1.2); ax3.set_zlim(0, 2.0)
        else:
            ax3.set_xlim(-0.6, 1.8); ax3.set_ylim(-1.6, 0.8); ax3.set_zlim(0, 2.0)
        ax3.view_init(elev=22, azim=-60); ax3.set_title('斜視')
        fig.suptitle(os.environ.get('VIDEO_TITLE', 'D2 同鏈乾跑重播（假世界運動學＋合成觀察，非 Isaac 物理）') + '  %s\nt=%.1f s   %s   門角 %.1f°%s' % (os.path.basename(PFX), t, stage_txt(t), math.degrees(phi), ('   抽屜開度 %.3f m' % dq_) if DRAWER else ''), fontsize=12)
        writer.grab_frame()
print('wrote', OUT, len(idx), 'frames')
