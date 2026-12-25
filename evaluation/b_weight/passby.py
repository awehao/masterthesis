#!/usr/bin/env python3
"""手臂在抓抽屜把手時，有人從車子後面走過（12/26；給貢獻第 1 項「避碰和手臂放在同一個求解器」當對照）。
為什麼要做：整晚 Isaac 的行人在手臂做事時都離車 1.2 m 以上，避碰限制沒機會作用，關掉也看不出差別（第 554、556 趟）。

受控對象、控制器同 coord_ceiling.py（真控制器、不開 ROS）。多放兩種障礙：抽屜櫃正面（靜物）、一個沿櫃子前方走道直走不讓路的人（半徑 0.25 m、0.15–0.30 m/s）。
他走的線離車的站位 0.38–0.72 m（車半徑 0.30＋人半徑 0.25＝0.55，小於這個車不讓就會碰到），時間落在「快抓到」到「拉開抽屜」之間。
做法：same＝避碰在求解器裡（現行）；off＝手臂做事時不放避碰限制（WB_OBS_ROWS=0）；ext＝求解時不管人，車的命令出來後再由外面一層同樣的安全規則推開（手臂不知道）；
      fast＝same＋有人靠近時放寬抓取點附近的車速上限（現行 0.06 m/s）；wait＝same＋拉抽屜的進度等車跟上（人擋住時手和抽屜停在原地）；both＝fast＋wait。
看什麼：有沒有碰到人、有沒有抓到並拉開、手離該在的位置最多差多少。
用法：passby.sh run <輸出.jsonl> <工作數> [幾種情況，預設 40] ／ passby.sh report <輸出.jsonl> ／ passby.sh one <情況> <做法>"""
import json
import math
import os
import sys
import time
import types

import numpy as np

import coord_ceiling as C

MODES = ('same', 'off', 'ext', 'fast', 'wait', 'both')
R_CAR, R_PED = 0.30, 0.25
W0, W1 = 0.03, 0.08                                                   # wait：車離拉抽屜的參考多遠開始放慢、多遠完全停住（m）
V_FREE = 0.20                                                         # fast：有人在 1.3 m 內時抓取點附近的車速上限（m/s）


def contexts(n=40):
    r = np.random.default_rng(20261226)
    return [dict(i=i, tag=C.TAGS[i % len(C.TAGS)], r=float(r.uniform(0.9, 1.5)), beta=float(r.uniform(-45, 45)), psi=float(r.uniform(-30, 30)), v0=float(r.choice([0.0, 0.26])),
                 dw=float(r.uniform(0.38, 0.72)), sgn=float(r.choice([-1, 1])), vp=float(r.uniform(0.15, 0.30)), tp=float(r.uniform(-1.5, 4.0))) for i in range(n)]


def run(cx, mode, t_close=None):
    """t_close：沒有人時的閉爪時刻（給人的時間對齊）；None＝不放人，只跑到閉爪。"""
    DC, PK, P, XO, K, R_ = C.DC, C.PK, C.P, C.XO, C.K, C.R_
    PHYS, NPH, DT, DS = P.PHYS, P.NPH, P.DT, P.D_STEPS
    ped = t_close is not None
    R = np.load(C.D_ + cx['tag'] + '_stub.npz')['rows']; ev = json.load(open(C.D_ + cx['tag'] + '_d2w.json'))['events']; t = R[:, 0]
    ld = [e['t'] for e in ev if e['what'] == 'pick_binned'][0]
    U = [e['t'] for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'UNFOLD' and e['t'] > ld][0]
    pv = [e for e in ev if e['what'] == 'pick_dr_pose_vision'][0]['pose']; DC.D.set_pose(*pv)
    q = R[np.searchsorted(t, U), 1:10].copy()
    pull = np.asarray(R_.D.PULL[:2], float); pull = pull / np.hypot(*pull)
    S = C.stands(pv); ref = S['C'] or S['R'] or S['L']; b_ref = np.asarray(ref['base'], float)
    a0 = math.atan2(pull[1], pull[0]) + math.radians(cx['beta'])
    q[:2] = b_ref[:2] + cx['r'] * np.array([math.cos(a0), math.sin(a0)]); q[2] = b_ref[2] + math.radians(cx['psi'])
    sel = R_.select_handle(q[:3])
    if sel is None:
        return dict(end='站位不可行')
    bg = np.asarray(sel['base'], float); bg[2] = q[2] + (bg[2] - q[2] + math.pi) % (2 * math.pi) - math.pi
    L = float(np.hypot(*(bg[:2] - q[:2]))); e = (bg[:2] - q[:2]) / L; q0 = q[:2].copy()
    at = lambda s: q0 + min(max(s, 0.0), L) * e                       # noqa: E731
    c_, s_ = math.cos(q[2]), math.sin(q[2]); u0 = np.r_[cx['v0'] * np.array([c_ * e[0] + s_ * e[1], -s_ * e[0] + c_ * e[1]]), np.zeros(7)]
    v3 = np.array([0.2775, 0.2775, 1.1327]); fl = {f.name for f in XO.dataclasses.fields(XO.GR.GMPCConfig)}
    kw = dict(N=20, dt=0.05, u_min=-v3, u_max=v3.copy(), a_max=np.array([6.25, 6.25, 25.51]), Q=np.diag([15., 15., 2.]), R=np.diag([2., 2., 1.]), S=np.diag([15., 15., 8.]), Qf=np.diag([75., 75., 10.]), wheel_coupling=True,
              cbf_alpha=3.0, cbf_safe_margin=0.38, cbf_slack_weight=500.0, cbf_eps0_scale=30.0, cbf_danger_thresh=0.4, cbf_Q_min_scale=0.2, cbf_slack_max_scale=20.0, cbf_near_steps=6, cbf_far_stride=1)
    rc = XO.GR.GMPCConfig(**{k_: v_ for k_, v_ in kw.items() if k_ in fl}); rc.cmd_ramp_w = (0.4, 0.6) if XO.BASE_RAMP else None
    rc.wheel_w_max, rc.wheel_a_max = rc.wheel_w_max * XO.WHEEL_FRAC[0], rc.wheel_a_max * XO.WHEEL_FRAC[1]
    mpc = XO.GR.GMPC(rc)
    if mode in ('off', 'ext'):
        import wb_ablate
        wb_ablate.wrap(mpc)
    src = types.SimpleNamespace(mpc=mpc, cfg=C.C0.make_cfg(C.ident), s=q[3:].copy(), pipe=[u0.copy() for _ in range(DS)], u_prev=u0.copy(), u_last=u0.copy(),
                                lim_lo=np.asarray(XO.LITE6_SAFE.lower, float) + 0.05, lim_hi=np.asarray(XO.LITE6_SAFE.upper, float) - 0.05, nav_in=None, T_WH0=C.Tw, phi_now=math.radians(85), _pool=None,
                                finger_meas=(0.0089, 0.0089), T_rel_stow=K.fk(np.r_[np.zeros(3), q[3:]], 'link_tcp'), T_HE=None, door_end=None)
    Ta = max(4.0, L / 0.12 + 2.0)
    app = dict(kind='drawer', base_goal=[float(x) for x in bg], T=Ta, T_b=max(1.5, Ta - 1.5), t_l0=max(0.5, Ta - 2.5), T_grasp=sel['T_grasp'], q_grasp=sel['q_grasp'], pull=[float(R_.D.PULL[0]), float(R_.D.PULL[1])],
               open_m=float(R_.OPEN_M), drawer_pose=pv, flow=dict(b0=[float(x) for x in bg], v_cap=0.06, r_turn=1.3, r_in=0.4))
    c = DC.DrawerCtrl(src, 0.0, app)
    near = [False]
    if mode in ('wait', 'both'):
        adv = c._advance

        def _adv(q_):
            if c.phase == 'PULL':                                     # 拉開的時鐘依「車離參考多遠」放慢：起點時刻往後移，時限也跟著移；總共最多等 20 s
                b_ = np.asarray(c.b_p0, float)[:2] + c._pull_s(c.t) * np.asarray(c.pull, float)[:2]
                g_ = min(max((W1 - float(np.hypot(*(np.asarray(q_[:2], float) - b_)))) / (W1 - W0), 0.0), 1.0)
                if held[0] < 20.0:
                    c.t_ph0 += (1.0 - g_) * NPH * PHYS; held[0] += (1.0 - g_) * NPH * PHYS
            return adv(q_)
        held = [0.0]
        c._advance = _adv
    if mode in ('fast', 'both'):
        vc0 = c._flow_vc
        c._flow_vc = lambda qp: (None if vc0(qp) is None else max(vc0(qp), V_FREE)) if near[0] else vc0(qp)
    side = np.array([-pull[1], pull[0]]); h0 = np.asarray(sel['T_grasp'], float)[:2, 3]
    wall = [h0 - 0.03 * pull + a * side for a in (-0.25, 0.0, 0.25)]    # 抽屜櫃正面（把手後 3 cm）
    PP = lambda tt: bg[:2] + cx['dw'] * pull + cx['sgn'] * cx['vp'] * (tt - t_close - cx['tp']) * side   # noqa: E731
    vp = cx['sgn'] * cx['vp'] * side
    s = q[3:].copy(); rows = []; s_arc = 0.0; halted = False; end = None; yaw_h = float(q[2]); t_cl = t_pl = None; al = C.al; dT = []
    alpha, need = 3.0, R_CAR + 0.08 + R_PED
    for n in range(int(40 / PHYS)):
        tt = n * PHYS; p = PP(tt) if ped else None
        if n % NPH == 0:
            s_arc = max(s_arc, float((q[:2] - q0) @ e)); halted = halted or float(np.hypot(*(q[:2] - bg[:2]))) < 0.26
            near[0] = ped and float(np.hypot(*(p - q[:2]))) < 1.3
            c0, s0 = math.cos(q[2]), math.sin(q[2]); r = []
            body = lambda w: [float(c0 * w[0] + s0 * w[1]), float(-s0 * w[0] + c0 * w[1])]   # noqa: E731
            for k in range(XO.N + 1):
                r.append(body(at(s_arc + 0.26 * k * DT) - q[:2]) + [(yaw_h - q[2] + math.pi) % (2 * math.pi) - math.pi])
            r = np.array(r); xi = []
            for k in range(XO.N + 1):
                a, b = r[min(k, XO.N - 1)], r[min(k, XO.N - 1) + 1]; dd = (b[:2] - a[:2]) / DT; ca, sa = math.cos(a[2]), math.sin(a[2]); xi += [ca * dd[0] + sa * dd[1], -sa * dd[0] + ca * dd[1], 0.0]
            obs = [body(w - q[:2]) + [0.0, 0.0, 0.0, 0.38, 1.0] for w in wall]
            if ped and float(np.hypot(*(p - q[:2]))) < 3.0:
                obs.append(body(p - q[:2]) + [R_PED] + body(vp) + [float('nan'), 0.0])
            c.nav_in = dict(t=tt, X_rel=r.ravel().tolist(), xi_ref=xi, obs=obs, u_min0=-0.2775, halted=bool(halted), stale=False)
        fc = c.finger_cmd if c.finger_cmd is not None else 0.0089
        out = c.step(tt, q, math.radians(85), finger_meas=(max(fc, 0.0018),) * 2, finger_force=(3.0, 3.0) if fc < 0.002 else (0.0, 0.0))
        ua = np.asarray(out['base_twist'], float).copy(); s = np.asarray(out['arm_target'], float).copy()
        cq, sq = math.cos(q[2]), math.sin(q[2]); vw = np.array([cq * ua[0] - sq * ua[1], sq * ua[0] + cq * ua[1]])
        if mode == 'ext' and ped:                                     # 控制器外面的安全層：同一條規則（α 3、一樣的距離），只改車的速度
            d = q[:2] - p; D = float(np.hypot(*d)); nn = d / max(D, 1e-6)
            lack = float(nn @ vp) - alpha * (D * D - need * need) / (2 * max(D, 1e-6)) - float(nn @ vw)
            if lack > 0:
                vw = vw + lack * nn; sp = float(np.hypot(*vw)); vw = vw * min(1.0, 0.2775 / max(sp, 1e-9))
        q = q.copy(); q[:2] += PHYS * vw; q[2] += PHYS * ua[2]; q[3:] = q[3:] + al * (s - q[3:])
        Tm = K.fk(q, 'link_tcp')[:3, 3]
        if c.phase == 'CLOSE' and t_cl is None:
            t_cl = tt
            if not ped:
                return dict(end='ok', T=t_cl)
        if c.phase == 'PULL' and t_pl is None:
            t_pl = tt
        if t_cl is not None and c.phase in ('CLOSE', 'CONFIRM', 'PULL'):
            Tg = c._pull_target(tt)[:3, 3] if c.phase == 'PULL' else np.asarray(c.T_grasp, float)[:3, 3]
            dT.append(1000 * float(np.linalg.norm(Tm - Tg)))
        rows.append(np.r_[tt, q[:3], vw, ua[2], Tm, p if ped else (np.nan, np.nan)])
        if c.stop is not None:
            end = '停：' + str(c.stop)[:80]; break
        if t_pl is not None and c.phase not in ('PULL',):
            end = 'ok'; break
    Z = np.array(rows)
    if not ped:
        return dict(end=end or '逾時', T=None)
    D = np.hypot(Z[:, 1] - Z[:, -2], Z[:, 2] - Z[:, -1]) - R_CAR - R_PED
    w = np.hypot(*(Z[:, None, 1:3] - np.array(wall)[None]).transpose(2, 0, 1)).min(1) - R_CAR
    return dict(end=end or '逾時', T=t_cl, T_end=round(float(Z[-1, 0]), 2), clr=round(float(D.min()), 3), hit_s=round(float((D < 0).sum() * PHYS), 2), wall=round(float(w.min()), 3), hand_max=round(max(dT), 1) if dT else None,
                hand_p95=round(float(np.percentile(dT, 95)), 1) if dT else None, move=round(float(np.hypot(Z[:, 1] - bg[0], Z[:, 2] - bg[1])[Z[:, 0] >= (t_cl or 1e9)].max()), 3) if t_cl else None)


def job(a):
    cx, mode = a
    if 'DC' not in vars(C):
        C._load()
    w = time.time()
    try:
        k = (cx['i'],)
        if k not in _T0:
            _T0[k] = run(cx, 'same')
        o = run(cx, mode, _T0[k]['T']) if _T0[k].get('T') else dict(end='沒有人時就抓不到：' + str(_T0[k]['end']))
    except Exception as x:                                            # noqa: BLE001
        o = dict(end='例外 ' + repr(x)[:160])
    return dict(ctx=cx['i'], mode=mode, dw=round(cx['dw'], 3), tp=round(cx['tp'], 2), vp=round(cx['vp'], 2), wall_s=round(time.time() - w, 1), **o)


_T0 = {}


def jobs_of(cx):
    return [job((cx, m)) for m in MODES]                              # 同一種情況的四種做法放同一個工作，沒有人的那趟只跑一次


def report(f):
    R = [json.loads(x) for x in open(f)]; X = {(r['ctx'], r['mode']): r for r in R}
    cs = sorted({r['ctx'] for r in R if all((r['ctx'], m) in X for m in MODES)}); cs = [c for c in cs if not any('沒有人時' in X[(c, m)]['end'] or '不可行' in X[(c, m)]['end'] for m in MODES)]
    nm = dict(same='同一個求解器（現行）', off='手臂做事時不管人', ext='避碰放在控制器外面', fast='現行＋有人靠近時放寬車速', wait='現行＋拉抽屜等車跟上', both='現行＋兩個都加')
    print('%d 種情況（人走的線離站位 0.38–0.72 m；車不讓的話，小於 0.55 m 會碰到：%d 種）\n' % (len(cs), sum(X[(c, 'same')]['dw'] < 0.55 for c in cs)))
    print('| 做法 | 碰到人 | 抓到並拉開 | 兩個都做到 | 離人最近 m（中位／最小） | 手偏最多 mm（中位／最大） | 閉爪時刻 s |\n|---|---|---|---|---|---|---|')
    for m in MODES:
        r = [X[(c, m)] for c in cs]; ok = [x['end'] == 'ok' for x in r]; hit = [x.get('clr') is not None and x['clr'] < 0 for x in r]
        h = [x['hand_max'] for x, o in zip(r, ok) if o and x.get('hand_max') is not None]; k = [x['clr'] for x in r if x.get('clr') is not None]; T = [x['T'] for x in r if x.get('T')]
        print('| %s | %d | %d | %d | %.2f／%.2f | %.1f／%.1f | %.1f |' % (nm[m], sum(hit), sum(ok), sum(o and not b for o, b in zip(ok, hit)), np.median(k), min(k), np.median(h) if h else np.nan, max(h) if h else np.nan, np.mean(T) if T else np.nan))
    for m in MODES:
        b = ['%d：%s' % (c, X[(c, m)]['end']) for c in cs if X[(c, m)]['end'] != 'ok']
        if b:
            print('- %s 沒完成：%s' % (nm[m], '；'.join(b[:12])))


if __name__ == '__main__':
    if sys.argv[1] == 'report':
        report(sys.argv[2])
    elif sys.argv[1] == 'one':
        C._load(); cx = contexts()[int(sys.argv[2])]; print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in cx.items()})
        for m_ in sys.argv[3].split(','):
            print(json.dumps(job((cx, m_)), ensure_ascii=False), flush=True)
    else:
        import multiprocessing as mp
        C._load(); f_, n_ = sys.argv[2], int(sys.argv[3]); cx_ = contexts(int(sys.argv[4]) if len(sys.argv) > 4 else 40)
        done = {json.loads(x)['ctx'] for x in open(f_)} if os.path.exists(f_) else set(); t0 = time.time()
        with mp.get_context('fork').Pool(n_) as Po, open(f_, 'a') as f:
            for i_, o_ in enumerate(Po.imap_unordered(jobs_of, [c for c in cx_ if c['i'] not in done])):
                f.write(''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in o_)); f.flush()
                print('%d 種 %.0f s' % (i_ + 1, time.time() - t0), flush=True)
        report(f_)
