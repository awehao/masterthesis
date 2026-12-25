#!/usr/bin/env python3
"""手臂模型的兩個部分各有什麼用（12/26；給貢獻第 3 項）：慢半拍（反應時間）、下垂（重力造成的固定偏差）。
為什麼要做：Isaac 把整個手臂模型關掉（W2_DIRECT=1）每次都在抓抽屜把手時手低 21 mm 撞上，但那是「下垂」的作用，不能拿來說「慢半拍」有用。

控制器、情況同 coord_ceiling.py（開過去、伸手、閉爪；不放行人）。受控對象：實測的反應時間 105 ms＋隨姿勢變的下垂（見 sag()，Isaac 靜止時量的）。
控制器的模型四種：full＝兩個都有（現行；下垂用門把那段估到的固定值）；L＝不知道慢半拍、知道下垂；S＝知道慢半拍、不知道下垂；D＝都不知道（W2_DIRECT=1）。
另一種 A＝模型同現行，但關掉「照量到的手位置慢慢修目標」（論文 3.7.2 的 TCP 位置積分；DR_AIM_K=0）；SA＝不知道下垂、也不慢慢修。
G＝full＋下垂估計隨手臂姿勢用重力更新（現行是門把那段估到一個值就固定；抓抽屜把手的姿勢下垂大得多，差的部分要靠慢慢修）。
用法：arm_parts.sh run <輸出.jsonl> <工作數> ／ report <輸出.jsonl> ／ one <情況> <full,L,S,D>"""
import json
import math
import os
import sys
import time
import types

import numpy as np

import coord_ceiling as C

D_HAT = np.array([0.2, 12.2, -9.7, -1.1, 0.0, 0.0]) * 1e-3           # 控制器帶著的下垂估計（rad）：Isaac 抓門把時估到、之後不再更新（收臂停住時 目標−命令 反推，第 553、554、557 趟都一樣）
Q_HAT = np.array([-0.40, 0.06, 1.58, -1.46, -0.42, -0.115])           # 估到那個值時手臂的姿勢（抓門把；G 用它當起點）


def grav(q):
    """重力力矩／關節剛度（rad），用控制器自己的手臂質量模型。"""
    global _G
    if _G is None:
        import door_body_model as BM
        import door_fast_kin as DFK
        _G = DFK.FastGravity2(C.K, BM.arm_bodies(C.K))
    return _G(np.r_[np.zeros(3), np.asarray(q, float)]) / 600.0


def sag(q):
    """實際下垂（rad）＝重力力矩／關節剛度，再照 Isaac 第 554、557 趟靜止時量到的「實際−命令」配一條直線（第 2 軸 1.15 倍＋1.8 mrad，第 3 軸 1.1 倍−0.5 mrad）。
    抓抽屜把手的姿勢：第 2 軸 30、第 3 軸 −11 mrad ⇒ 手低約 20 mm，和第 553–559 趟拆出來的一樣。"""
    g = grav(q)
    return np.array([0.0, 1.15 * g[1] + 1.8e-3, 1.1 * g[2] - 0.5e-3, 0.0, g[4] + 0.5e-3, 0.0])


_G, _AIM = None, {}
MODES = ('full', 'G', 'S', 'D', 'A', 'L')


def cfg_of(mode):
    S = C.C0.S
    ident = C.ident
    c = C.C0.make_cfg(ident)
    if mode == 'env':                                                 # 用正式程式的開關 W2_DIRECT（核對開關做的事和 L／S／D 一樣）
        c.arm_model.bias = np.asarray(c.arm_model.alpha, float) * D_HAT
        return c
    al = np.asarray(ident['alpha'], float)
    a = al if mode in ('full', 'S', 'A', 'SA', 'G') else np.full(6, 1.0 - 1e-6)
    b = a * D_HAT if mode in ('full', 'L', 'A', 'G') else np.zeros(6)
    c.arm_model = S.ArmSetpointModel(alpha=a, bias=b, phys_dt=ident['phys_dt_measured_s'])
    return c


def run(cx, mode):
    DC, P, XO, K, R_ = C.DC, C.P, C.XO, C.K, C.R_
    k0 = _AIM.setdefault('k', C.PK.AIM_K)                             # 先記住原值再改（同一個程序會輪流跑不同模式）
    C.PK.AIM_K = 0.0 if mode in ('A', 'SA') else k0
    PHYS, NPH, DT, DS = P.PHYS, P.NPH, P.DT, P.D_STEPS
    R = np.load(C.D_ + cx['tag'] + '_stub.npz')['rows']; ev = json.load(open(C.D_ + cx['tag'] + '_d2w.json'))['events']; t = R[:, 0]
    ld = [e['t'] for e in ev if e['what'] == 'pick_binned'][0]
    U = [e['t'] for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'UNFOLD' and e['t'] > ld][0]
    pv = [e for e in ev if e['what'] == 'pick_dr_pose_vision'][0]['pose']; DC.D.set_pose(*pv)
    q = R[np.searchsorted(t, U), 1:10].copy()
    S = C.stands(pv); ref = S['C'] or S['R'] or S['L']; b_ref = np.asarray(ref['base'], float)
    a0 = math.atan2(R_.D.PULL[1], R_.D.PULL[0]) + math.radians(cx['beta'])
    q[:2] = b_ref[:2] + cx['r'] * np.array([math.cos(a0), math.sin(a0)]); q[2] = b_ref[2] + math.radians(cx['psi'])
    sel = R_.select_handle(q[:3])
    if sel is None:
        return dict(end='站位不可行')
    bg = np.asarray(sel['base'], float); bg[2] = q[2] + (bg[2] - q[2] + math.pi) % (2 * math.pi) - math.pi
    L = float(np.hypot(*(bg[:2] - q[:2]))); e = (bg[:2] - q[:2]) / L; q0 = q[:2].copy(); at = lambda s: q0 + min(max(s, 0.0), L) * e   # noqa: E731
    c_, s_ = math.cos(q[2]), math.sin(q[2]); u0 = np.r_[cx['v0'] * np.array([c_ * e[0] + s_ * e[1], -s_ * e[0] + c_ * e[1]]), np.zeros(7)]
    v3 = np.array([0.2775, 0.2775, 1.1327]); fl = {f.name for f in XO.dataclasses.fields(XO.GR.GMPCConfig)}
    kw = dict(N=20, dt=0.05, u_min=-v3, u_max=v3.copy(), a_max=np.array([6.25, 6.25, 25.51]), Q=np.diag([15., 15., 2.]), R=np.diag([2., 2., 1.]), S=np.diag([15., 15., 8.]), Qf=np.diag([75., 75., 10.]), wheel_coupling=True,
              cbf_alpha=3.0, cbf_safe_margin=0.38, cbf_slack_weight=500.0, cbf_eps0_scale=30.0, cbf_danger_thresh=0.4, cbf_Q_min_scale=0.2, cbf_slack_max_scale=20.0, cbf_near_steps=6, cbf_far_stride=1)
    rc = XO.GR.GMPCConfig(**{k_: v_ for k_, v_ in kw.items() if k_ in fl}); rc.cmd_ramp_w = (0.4, 0.6) if XO.BASE_RAMP else None
    rc.wheel_w_max, rc.wheel_a_max = rc.wheel_w_max * XO.WHEEL_FRAC[0], rc.wheel_a_max * XO.WHEEL_FRAC[1]
    s0 = q[3:] - sag(q[3:])                                               # 起步時手臂靜止：命令角度＝實際角度−下垂
    src = types.SimpleNamespace(mpc=XO.GR.GMPC(rc), cfg=cfg_of(mode), s=s0.copy(), pipe=[u0.copy() for _ in range(DS)], u_prev=u0.copy(), u_last=u0.copy(),
                                lim_lo=np.asarray(XO.LITE6_SAFE.lower, float) + 0.05, lim_hi=np.asarray(XO.LITE6_SAFE.upper, float) - 0.05, nav_in=None, T_WH0=C.Tw, phi_now=math.radians(85), _pool=None,
                                finger_meas=(0.0089, 0.0089), T_rel_stow=K.fk(np.r_[np.zeros(3), q[3:]], 'link_tcp'), T_HE=None, door_end=None)
    Ta = max(4.0, L / 0.12 + 2.0)
    app = dict(kind='drawer', base_goal=[float(x) for x in bg], T=Ta, T_b=max(1.5, Ta - 1.5), t_l0=max(0.5, Ta - 2.5), T_grasp=sel['T_grasp'], q_grasp=sel['q_grasp'], pull=[float(R_.D.PULL[0]), float(R_.D.PULL[1])],
               open_m=float(R_.OPEN_M), drawer_pose=pv, flow=dict(b0=[float(x) for x in bg], v_cap=0.06, r_turn=1.3, r_in=0.4))
    c = DC.DrawerCtrl(src, 0.0, app)
    Tg = np.asarray(sel['T_grasp'], float)[:3, 3]; n_ = np.r_[np.asarray(R_.D.PULL[:2], float), 0.0]; sd = np.array([-n_[1], n_[0], 0.0])
    s = s0.copy(); rows = []; s_arc = 0.0; halted = False; end = None; yaw_h = float(q[2]); al = C.al; t_cl = None
    SP = C.C0.S; seg = [dict(arm_target=s0.copy(), base_twist=u0[:3].copy()) for _ in range(NPH)]        # 第一拍播放的段：手臂不動、底盤維持目前速度

    def plant_model(q_, s_, sn, bt):                                  # 同 door_ahead_exec._plant：用控制器自己的模型（含／不含慢半拍、下垂）推一步
        return SP.plant_phys_step(q_, np.asarray(s_, float), np.r_[np.asarray(bt, float), (np.asarray(sn, float) - np.asarray(s_, float)) / PHYS], c.cfg, 1)[0]
    for n in range(int(32 / PHYS) // NPH):
        tt = n * NPH * PHYS; tn = tt + NPH * PHYS                     # 本拍量測時刻；這次算的是下一拍的命令
        s_arc = max(s_arc, float((q[:2] - q0) @ e)); halted = halted or float(np.hypot(*(q[:2] - bg[:2]))) < 0.26
        c0, s0_ = math.cos(q[2]), math.sin(q[2]); r = []
        for k in range(XO.N + 1):
            d = at(s_arc + 0.26 * k * DT) - q[:2]
            r.append([c0 * d[0] + s0_ * d[1], -s0_ * d[0] + c0 * d[1], (yaw_h - q[2] + math.pi) % (2 * math.pi) - math.pi])
        r = np.array(r); xi = []
        for k in range(XO.N + 1):
            a, b = r[min(k, XO.N - 1)], r[min(k, XO.N - 1) + 1]; dd = (b[:2] - a[:2]) / DT; ca, sa = math.cos(a[2]), math.sin(a[2]); xi += [ca * dd[0] + sa * dd[1], -sa * dd[0] + ca * dd[1], 0.0]
        c.nav_in = dict(t=tn, X_rel=r.ravel().tolist(), xi_ref=xi, obs=[], u_min0=-0.2775, halted=bool(halted), stale=False)
        c._q_meas = q.copy(); qp, sc = q.copy(), s.copy()
        if mode == 'G':
            c.cfg.arm_model.bias = np.asarray(c.cfg.arm_model.alpha, float) * (D_HAT + grav(q[3:]) - grav(Q_HAT))
        for x in seg:
            qp = plant_model(qp, sc, x['arm_target'], x['base_twist']); sc = np.asarray(x['arm_target'], float)
        fc = c.finger_cmd if c.finger_cmd is not None else 0.0089; new = []; qj, sj = qp.copy(), sc.copy()
        for k in range(NPH):
            o = c.step(tn + k * PHYS, qj.copy(), math.radians(85), finger_meas=(max(fc, 0.0018),) * 2, finger_force=(3.0, 3.0) if fc < 0.002 else (0.0, 0.0))
            new.append(dict(arm_target=np.asarray(o['arm_target'], float).copy(), base_twist=np.asarray(o['base_twist'], float).copy()))
            qj = plant_model(qj, sj, new[-1]['arm_target'], new[-1]['base_twist']); sj = new[-1]['arm_target']
        for k, x in enumerate(seg):                                   # 這一拍實際播放的是上一拍算好的段
            ua, s = x['base_twist'], np.asarray(x['arm_target'], float).copy(); cq, sq = math.cos(q[2]), math.sin(q[2]); q = q.copy()
            q[:3] += PHYS * np.array([cq * ua[0] - sq * ua[1], sq * ua[0] + cq * ua[1], ua[2]]); q[3:] = q[3:] + al * (s + sag(q[3:]) - q[3:])
            d = K.fk(q, 'link_tcp')[:3, 3] - Tg; rows.append((tt + k * PHYS, 1000 * d @ n_, 1000 * d @ sd, 1000 * d[2], float(np.hypot(*ua[:2]))))
        seg = new
        if c.stop is not None:
            end = '停：' + str(c.stop)[:80]; break
        if c.phase == 'CLOSE':
            t_cl = tn; end = 'ok'; break
    Z = np.array(rows); near = Z[(Z[:, 1] < 15.0) & (Z[:, 0] > Z[-1, 0] - 4.0)]   # 手指開始跨過橫桿（TCP 離抓取點 15 mm 內；Isaac 555／559 在 14 mm 撞上）起到閉爪
    if os.environ.get('TRAJ'):                                        # 畫圖用：t s、離抓取點（沿拉出方向）mm、側向 mm、上下 mm、底盤速度 m/s
        np.save('%s/%s_%s_%s.npy' % (os.environ['TRAJ'], os.environ.get('CFG', 'O'), cx['i'], mode), Z)
    hit = near[np.abs(near[:, 3]) > 7.4]                              # 張開 8.9 mm、夾住時 1.5 mm ⇒ 上下各有 7.4 mm 間隙
    return dict(end=end or '逾時', T=t_cl, dz_line=None if not len(near) else round(float(near[0, 3]), 1), dz_end=round(float(Z[-1, 3]), 1), hit=bool(len(hit)), along_end=round(float(Z[-1, 1]), 1), side_end=round(float(Z[-1, 2]), 1),
                hand=round(float(np.linalg.norm(Z[-1, 1:4])), 1), v_base=round(float(near[:, 4].mean()), 3) if len(near) else None)


def job(a):
    cx, mode = a
    if 'DC' not in vars(C):
        C._load()
    w = time.time()
    try:
        o = run(cx, mode)
    except Exception as x:                                            # noqa: BLE001
        o = dict(end='例外 ' + repr(x)[:160])
    return dict(ctx=cx['i'], mode=mode, wall_s=round(time.time() - w, 1), **o)


def report(f):
    R = [json.loads(x) for x in open(f)]; X = {(r['ctx'], r['mode']): r for r in R}
    cs = sorted({r['ctx'] for r in R if all((r['ctx'], m) in X for m in MODES)})
    nm = dict(G='現行＋下垂隨姿勢更新', full='兩個都有（現行）', L='不知道慢半拍', S='不知道下垂', D='都不知道', A='兩個都有，但不慢慢修手的目標', SA='不知道下垂，也不慢慢修手的目標')
    print('%d 種情況\n\n| 控制器的手臂模型 | 有閉爪 | 靠近時會撞到把手 | 手指跨上把手時上下偏 mm（中位） | 閉爪時手差 mm（中位／最大） | 閉爪時刻 s |\n|---|---|---|---|---|---|' % len(cs))
    for m in MODES:
        r = [X[(c, m)] for c in cs]; ok = [x for x in r if x['end'] == 'ok']; h = [x['hand'] for x in ok]; z = [x['dz_line'] for x in r if x.get('dz_line') is not None]; T = [X[(c, m)]['T'] - X[(c, 'full')]['T'] for c in cs if X[(c, m)].get('T') and X[(c, 'full')].get('T')]
        print('| %s | %d | %d | %+.1f | %s | %s |' % (nm[m], len(ok), sum(bool(x.get('hit')) for x in r), np.median(z) if z else np.nan, '%.1f／%.1f' % (np.median(h), max(h)) if h else '—', '%+.2f' % np.mean(T) if T else '—'))
        b = ['%d：%s' % (x['ctx'], x['end']) for x in r if x['end'] != 'ok']
        if b:
            print('  沒閉爪：' + '；'.join(b[:6]), file=sys.stderr)


if __name__ == '__main__':
    cx_ = [dict(c, hold=None) for c in C.contexts()]
    if sys.argv[1] == 'report':
        report(sys.argv[2])
    elif sys.argv[1] == 'one':
        C._load()
        for m_ in sys.argv[3].split(','):
            print(json.dumps(job((cx_[int(sys.argv[2])], m_)), ensure_ascii=False), flush=True)
    else:
        import multiprocessing as mp
        C._load(); f_, n_ = sys.argv[2], int(sys.argv[3]); done = {(json.loads(x)['ctx'], json.loads(x)['mode']) for x in open(f_)} if os.path.exists(f_) else set(); t0 = time.time()
        with mp.get_context('fork').Pool(n_) as Po, open(f_, 'a') as f:
            for o_ in Po.imap_unordered(job, [(c, m) for c in cx_ for m in MODES if (c['i'], m) not in done]):
                f.write(json.dumps(o_, ensure_ascii=False) + '\n'); f.flush()
        print('%.0f s' % (time.time() - t0)); report(f_)
