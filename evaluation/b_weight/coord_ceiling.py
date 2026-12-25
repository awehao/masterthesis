#!/usr/bin/env python3
"""12/25 學習層的天花板測試：讓學習決定「車和手怎麼配合」值不值得做（Howard「學習層如何增加全身協調」）。

動作：伸手抓抽屜把手（底盤行進中展開手臂 → 抓取線 → 閉爪）。控制器原樣（door_drawer_ctrl，DR_JBLEND=1），受控對象同替身（8 步管線＋手臂一階＋理想底盤），不開 ROS。
情況（24 種，亂數種子固定）：起點方向 ±60°、距離 0.9–1.9 m、車頭偏 ±40°、起步車速、三分之一會被行人擋住停 1–3 s、手臂起始構型取自實際紀錄。
配合方式（33 組）：站位（現行規則／左／中／右）× 底盤減速度 × 減到慢速時離站位多遠 × 手臂關節峰速 × 最後靠近的車速。
看什麼：每種情況各挑最好的一組 比 全部用同一組最好的，差多少（＝學得再好也只能贏這麼多）。挑選和驗算用不同的小擾動（A 挑、B 驗），避免「剛好運氣好」。
用法：coord_ceiling.sh run <輸出.jsonl> <工作數> ／ coord_ceiling.sh verify <輸出.jsonl> <工作數> ／ coord_ceiling.sh report <輸出.jsonl>"""
import itertools, json, math, os, sys, time, types
import numpy as np
E = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [E + '/motm_b', E, E + '/b_weight']
D_ = E + '/results/motm_direct/d2/'
TAGS = ['a6_C6_s1', 'a6_C6_s2', 'a6_C6_s3', 'c2_C_s1', 'c2_C_s2', 'c2_C_s3']
BASE = dict(stand='def', A=0.10, DS=0.18, QD=0.65, V=0.06)              # 現行設定
FULL = [dict(stand=s, A=a, DS=d, QD=q, V=v) for s, a, d, q, v in itertools.product(('def', 'L', 'C', 'R'), (0.10, 0.20), (0.10, 0.18), (0.65, 0.95), (0.06, 0.10))]
SETS = [BASE] + [s for s in FULL if s != BASE and ((s['A'] > 0.15) + (s['DS'] < 0.15) + (s['QD'] > 0.8) + (s['V'] > 0.08)) % 2 == 0]   # 每種站位取一半的組合（四個因子的單獨影響都分得開）
KEY = lambda s: f"{s['stand']},A{s['A']},DS{s['DS']},QD{s['QD']},V{s['V']}"   # noqa: E731


def contexts(n=24):
    r = np.random.default_rng(20261225)
    out = []
    for i in range(n):
        out.append(dict(i=i, tag=TAGS[i % len(TAGS)], r=float(r.uniform(0.9, 1.9)), beta=float(r.uniform(-60, 60)), psi=float(r.uniform(-40, 40)), v0=float(r.choice([0.0, 0.26])),
                        hold=[float(r.uniform(0.45, 0.9)), float(r.uniform(1.0, 3.0))] if i % 3 == 2 else None))
    return out


def _load():
    global DC, PK, P, G, XO, K, C0, SS, R_, ident, al, Tw
    import door_drawer_ctrl as DC
    PK = DC.PK; P = DC.P; G = P.G; XO = P.XO; K = P.K; C0 = P.C0
    if os.environ.get('B_W') or os.environ.get('B_W_POLICY'):
        from b_weight import weights as _BW
        _BW.install()
    import drawer_reach as R_
    import seg_score as SS
    ident = json.load(open(E + '/results/wgmpc_arm_sp_ident_free4.json')); al = np.asarray(ident['alpha'], float)
    Tw = np.load(E + '/runs/m8house_door_full_2/plan.npz')['T_WH_bind']


_C = {}


def stands(pv):
    """每種左右位置各挑離奇異點最遠的站位（要抓得到關著和拉開後的把手，同 select_handle 的檢查）。"""
    k = tuple(np.round(pv, 5))
    if k in _C:
        return _C[k]
    D = DC.D; D.set_pose(*pv); h0 = D.handle_T(0.0)[:3, 3]; out = {}
    for nm, lats in (('L', (-0.20, -0.15)), ('C', (0.0,)), ('R', (0.15, 0.20))):
        best = None
        for b in R_._frame_bases(h0, np.arange(0.40, 0.66, 0.05), lats, (0.0,)):
            g0 = R_._ik_ok(lambda f: D.handle_T(0.0, f), b, 0.0)
            if g0 is None:
                continue
            g1 = R_._ik_ok(lambda f: D.handle_T(R_.OPEN_M, f), b + np.r_[R_.OPEN_M * D.PULL[:2], 0.0], R_.OPEN_M)
            if g1 is None:
                continue
            sg = min(g0['sigma'], g1['sigma'])
            if best is None or sg > best['sigma_min']:
                best = dict(base=b.tolist(), flip=bool(g0['flip']), sigma_min=sg, T_grasp=D.handle_T(0.0, g0['flip']).tolist(), q_grasp=[float(x) for x in g0['q']])
        out[nm] = best
    D.set_open(0.0)
    _C[k] = out
    return out


def run(cx, st, pert=0):
    PHYS, NPH, DT, DS = P.PHYS, P.NPH, P.DT, P.D_STEPS
    DC.HJ_A, DC.HJ_DS, DC.HJ_QD = st['A'], st['DS'], (st['QD'], max(1.0, st['QD'] + 0.2))
    R = np.load(D_ + cx['tag'] + '_stub.npz')['rows']; ev = json.load(open(D_ + cx['tag'] + '_d2w.json'))['events']; t = R[:, 0]
    ld = [e['t'] for e in ev if e['what'] == 'pick_binned'][0]
    U = [e['t'] for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'UNFOLD' and e['t'] > ld][0]
    pv = [e for e in ev if e['what'] == 'pick_dr_pose_vision'][0]['pose']; DC.D.set_pose(*pv)
    q = R[np.searchsorted(t, U), 1:10].copy()
    S = stands(pv); ref = S['C'] or S['R'] or S['L']; b_ref = np.asarray(ref['base'], float)
    rp = np.random.default_rng(1000 * cx['i'] + pert)
    d_ = rp.normal(0, 1, 4) * (0.02, 1.5, 2.0, 0.0) if pert else np.zeros(4)     # B 組：起點差 2 cm、方向差 1.5°、車頭差 2°
    a0 = math.atan2(R_.D.PULL[1], R_.D.PULL[0]) + math.radians(cx['beta'] + d_[1])
    q[:2] = b_ref[:2] + (cx['r'] + d_[0]) * np.array([math.cos(a0), math.sin(a0)]); q[2] = b_ref[2] + math.radians(cx['psi'] + d_[2])
    q[3:] += rp.normal(0, 0.003, 6) if pert else 0.0
    sel = R_.select_handle(q[:3]) if st['stand'] == 'def' else S[st['stand']]
    if sel is None:
        return dict(end='站位不可行', T=None)
    bg = np.asarray(sel['base'], float); bg[2] = q[2] + (bg[2] - q[2] + math.pi) % (2 * math.pi) - math.pi
    L = float(np.hypot(*(bg[:2] - q[:2]))); e = (bg[:2] - q[:2]) / L; at = lambda s: q0 + min(max(s, 0.0), L) * e   # noqa: E731
    q0 = q[:2].copy()
    c_, s_ = math.cos(q[2]), math.sin(q[2]); u0 = np.r_[cx['v0'] * np.array([c_ * e[0] + s_ * e[1], -s_ * e[0] + c_ * e[1]]), np.zeros(7)]
    v3 = np.array([0.2775, 0.2775, 1.1327]); fl = {f.name for f in XO.dataclasses.fields(XO.GR.GMPCConfig)}
    kw = dict(N=20, dt=0.05, u_min=-v3, u_max=v3.copy(), a_max=np.array([6.25, 6.25, 25.51]), Q=np.diag([15., 15., 2.]), R=np.diag([2., 2., 1.]), S=np.diag([15., 15., 8.]), Qf=np.diag([75., 75., 10.]), wheel_coupling=True,
              cbf_alpha=3.0, cbf_safe_margin=0.38, cbf_slack_weight=500.0, cbf_eps0_scale=30.0, cbf_danger_thresh=0.4, cbf_Q_min_scale=0.2, cbf_slack_max_scale=20.0, cbf_near_steps=6, cbf_far_stride=1)
    rc = XO.GR.GMPCConfig(**{k_: v_ for k_, v_ in kw.items() if k_ in fl}); rc.cmd_ramp_w = (0.4, 0.6) if XO.BASE_RAMP else None
    rc.wheel_w_max, rc.wheel_a_max = rc.wheel_w_max * XO.WHEEL_FRAC[0], rc.wheel_a_max * XO.WHEEL_FRAC[1]
    src = types.SimpleNamespace(mpc=XO.GR.GMPC(rc), cfg=C0.make_cfg(ident), s=q[3:].copy(), pipe=[u0.copy() for _ in range(DS)], u_prev=u0.copy(), u_last=u0.copy(),
                                lim_lo=np.asarray(XO.LITE6_SAFE.lower, float) + 0.05, lim_hi=np.asarray(XO.LITE6_SAFE.upper, float) - 0.05, nav_in=None, T_WH0=Tw, phi_now=math.radians(85), _pool=None,
                                finger_meas=(0.0089, 0.0089), T_rel_stow=K.fk(np.r_[np.zeros(3), q[3:]], 'link_tcp'), T_HE=None, door_end=None)
    Ta = max(4.0, L / 0.12 + 2.0)
    app = dict(kind='drawer', base_goal=[float(x) for x in bg], T=Ta, T_b=max(1.5, Ta - 1.5), t_l0=max(0.5, Ta - 2.5), T_grasp=sel['T_grasp'], q_grasp=sel['q_grasp'], pull=[float(R_.D.PULL[0]), float(R_.D.PULL[1])],
               open_m=float(R_.OPEN_M), drawer_pose=pv, flow=dict(b0=[float(x) for x in bg], v_cap=st['V'], r_turn=1.3, r_in=0.4))
    c = DC.DrawerCtrl(src, 0.0, app)
    EP = []; ev0 = c._ev                                              # 閉爪那一刻手差多少（門檻 5 mm）：太靠近門檻的設定，模擬裡過、實際會隨機失敗（12/25 夾筆的教訓）
    c._ev = lambda what, **k_: (EP.append(k_['ep_mm']) if what == 'pick_phase' and k_.get('phase') == 'CLOSE' and k_.get('ep_mm') is not None else None, ev0(what, **k_))[1]
    s = q[3:].copy(); pipe = [u0.copy() for _ in range(DS)]; rows = []; s_arc = 0.0; halted = False; end = None; yaw_h = float(q[2]); th = None; t_cl = None
    for n in range(int(32 / PHYS)):
        tt = n * PHYS
        if n % NPH == 0:
            s_arc = max(s_arc, float((q[:2] - q0) @ e)); d2g = float(np.hypot(*(q[:2] - bg[:2])))
            halted = halted or d2g < 0.26
            if cx['hold'] and th is None and d2g < cx['hold'][0]:
                th = tt
            stopd = th is not None and tt - th < cx['hold'][1]            # 被行人擋住：導航參考停在原地
            c0, s0 = math.cos(q[2]), math.sin(q[2]); r = []
            for k in range(XO.N + 1):
                d = at(s_arc + (0.0 if stopd else 0.26 * k * DT)) - q[:2]
                r.append([c0 * d[0] + s0 * d[1], -s0 * d[0] + c0 * d[1], (yaw_h - q[2] + math.pi) % (2 * math.pi) - math.pi])
            r = np.array(r); xi = []
            for k in range(XO.N + 1):
                a, b = r[min(k, XO.N - 1)], r[min(k, XO.N - 1) + 1]; dd = (b[:2] - a[:2]) / DT; ca, sa = math.cos(a[2]), math.sin(a[2]); xi += [ca * dd[0] + sa * dd[1], -sa * dd[0] + ca * dd[1], 0.0]
            c.nav_in = dict(t=tt, X_rel=r.ravel().tolist(), xi_ref=xi, obs=[], u_min0=-0.2775, halted=bool(halted and not stopd), stale=False)
        fc = c.finger_cmd if c.finger_cmd is not None else 0.0089
        out = c.step(tt, q, math.radians(85), finger_meas=(max(fc, 0.0018),) * 2, finger_force=(3.0, 3.0) if fc < 0.002 else (0.0, 0.0))
        pipe.append(np.r_[out['base_twist'], (out['arm_target'] - s) / PHYS]) if False else None
        ua = np.asarray(out['base_twist'], float); s = np.asarray(out['arm_target'], float).copy()
        cq, sq = math.cos(q[2]), math.sin(q[2]); q = q.copy(); q[:3] += PHYS * np.array([cq * ua[0] - sq * ua[1], sq * ua[0] + cq * ua[1], ua[2]]); q[3:] = q[3:] + al * (s - q[3:])
        rows.append(np.r_[tt, q, ua])
        if c.stop is not None:
            end = '停：' + str(c.stop)[:60]; break
        if c.phase == 'CLOSE' and t_cl is None:
            t_cl = tt
        if t_cl is not None and tt > t_cl + 0.5:
            end = 'ok'; break
    Z = np.array(rows); o = dict(end=end or '逾時', T=t_cl, hold=bool(cx['hold']), L=round(L, 3), bg=[round(float(x), 3) for x in bg], ep=EP[0] if EP else None)
    if t_cl is None or end != 'ok':
        o['T'] = None
        return o
    m = Z[:, 0] <= t_cl; Z = Z[m]
    qd = SS._ma(np.diff(Z[:, 4:10], axis=0) / PHYS, SS.SMOOTH_K); Ja = np.sqrt(((np.diff(qd, n=2, axis=0) / PHYS ** 2) ** 2).sum(1))
    vb = SS._ma(Z[:, 10:13], SS.SMOOTH_K); Jb = np.sqrt(((np.diff(vb, n=2, axis=0) / PHYS ** 2) ** 2)[:, :2].sum(1))
    vv = np.hypot(vb[:, 0], vb[:, 1]); qm = np.abs(qd).max(1); n_ = min(len(vv), len(qm))
    yy = np.unwrap(Z[:, 3])
    o.update(ja=float(np.sqrt((Ja ** 2).mean())), jb=float(np.sqrt((Jb ** 2).mean())), qpk=float(qm.max()), wait=float(PHYS * ((vv[:n_] < 0.02) & (qm[:n_] > 0.05)).sum()),
             idle=float(PHYS * ((vv[:n_] < 0.02) & (qm[:n_] <= 0.05)).sum()), yaw_ex=float(np.degrees(np.abs(np.diff(yy)).sum() - abs(yy[-1] - yy[0]))))
    return o


def job(a):
    cx, st, pert = a
    if 'DC' not in globals():
        _load()
    w = time.time()
    try:
        o = run(cx, st, pert)
    except Exception as x:                                            # noqa: BLE001
        o = dict(end='例外 ' + repr(x)[:120], T=None)
    return dict(ctx=cx['i'], key=KEY(st), pert=pert, wall=round(time.time() - w, 1), **o)


def go(J, out, jobs):
    import multiprocessing as mp
    done = {(r['ctx'], r['key'], r['pert']) for r in map(json.loads, open(out))} if os.path.exists(out) else set()
    J = [j for j in J if (j[0]['i'], KEY(j[1]), j[2]) not in done]
    t0 = time.time()
    with mp.get_context('fork').Pool(jobs) as Po, open(out, 'a') as f:
        for i, o in enumerate(Po.imap_unordered(job, J)):
            f.write(json.dumps(o, ensure_ascii=False) + '\n'); f.flush()
            if (i + 1) % 50 == 0:
                print(f'{i + 1}/{len(J)} {time.time() - t0:.0f} s', flush=True)
    print(f'完成 {len(J)} 趟，{time.time() - t0:.0f} s', flush=True)


def cost(R):
    """J＝時間比＋0.3×平順比（底盤、手臂急動各半），以現行設定的平均為 1；失敗算 3（同之前 RL 的評分方式）。"""
    B = [r for r in R if r['key'] == KEY(BASE) and r['T'] and r['pert'] == 0]
    T0, a0, b0 = (float(np.mean([r[k] for r in B])) for k in ('T', 'ja', 'jb'))
    return {(r['ctx'], r['key'], r['pert']): (r['T'] / T0 + 0.15 * (r['ja'] / a0 + r['jb'] / b0) if r['T'] else 3.0) for r in R}, (T0, a0, b0)


def report(out):
    R = [json.loads(x) for x in open(out)]; J, ref = cost(R); X = {(r['ctx'], r['key'], r['pert']): r for r in R}
    cs = sorted({r['ctx'] for r in R}); ks = [KEY(s) for s in SETS]
    print(f'{len(R)} 趟；現行設定平均：到閉爪 {ref[0]:.2f} s、手臂急動 {ref[1]:.2f}、底盤急動 {ref[2]:.2f}；失敗 {sum(r["T"] is None for r in R if r["pert"] == 0)} 趟')
    M = np.array([[J.get((c, k, 0), np.nan) for k in ks] for c in cs])
    fx = int(np.nanargmin(np.nanmean(M, 0))); per = np.nanargmin(M, 1)
    print('最好的固定一組：', ks[fx], ' 平均 J', round(float(np.nanmean(M[:, fx])), 3), '｜現行', round(float(np.nanmean(M[:, 0])), 3), '｜每種情況各挑最好', round(float(np.nanmean(np.nanmin(M, 1))), 3))
    P_ = sorted({r['pert'] for r in R} - {0})
    if P_:
        ok = [i for i, c in enumerate(cs) if all((c, k, p) in J for p in P_ for k in {ks[fx], ks[per[i]], ks[0]})]
        v = lambda f: np.array([np.mean([J[(cs[i], f(i), p)] for p in P_]) for i in ok])   # noqa: E731
        a, b, c0 = v(lambda i: ks[fx]), v(lambda i: ks[per[i]]), v(lambda i: ks[0])
        print(f'換一組小擾動驗算（{len(ok)} 種情況 × {len(P_)}）：現行 {c0.mean():.3f}、固定最好 {a.mean():.3f}、各挑最好 {b.mean():.3f} ⇒ 真正能多贏 {a.mean() - b.mean():.3f}')
        rn = np.random.default_rng(0); dd = a - b; bs = [dd[rn.integers(0, len(dd), len(dd))].mean() for _ in range(5000)]
        print('  95% 範圍', np.round(np.percentile(bs, [2.5, 97.5]), 3), '；同一設定換擾動的差（雜訊）', round(float(np.mean([abs(J[(cs[i], ks[fx], p)] - J[(cs[i], ks[fx], 0)]) for i in ok for p in P_])), 3))
        for nm, k_ in (('到閉爪時間 s', 'T'), ('手臂急動', 'ja'), ('底盤急動', 'jb'), ('車停著等手 s', 'wait'), ('車手都不動 s', 'idle')):
            g = lambda f: np.mean([X[(cs[i], f(i), p)][k_] for i in ok for p in P_ if X[(cs[i], f(i), p)]['T']])   # noqa: E731
            print(f'  {nm}：現行 {g(lambda i: ks[0]):.2f}／固定最好 {g(lambda i: ks[fx]):.2f}／各挑最好 {g(lambda i: ks[per[i]]):.2f}')
    import collections
    print('各情況挑到的：', collections.Counter(ks[p] for p in per).most_common(12))
    ep = lambda k_: [r['ep'] for r in R if r['key'] == k_ and r['T'] and r.get('ep') is not None]   # noqa: E731
    print('閉爪時手差 mm（門檻 5）：現行 最大 %.2f；固定最好 最大 %.2f；全部設定裡超過 4 mm 的趟 %d／%d' % (max(ep(ks[0]) or [0]), max(ep(ks[fx]) or [0]), sum((r.get('ep') or 0) > 4 for r in R if r['T']), sum(bool(r['T']) for r in R)))
    for f, vals in (('stand', ('def', 'L', 'C', 'R')), ('A', (0.10, 0.20)), ('DS', (0.10, 0.18)), ('QD', (0.65, 0.95)), ('V', (0.06, 0.10))):
        print('  單一因子', f, {str(v): round(float(np.nanmean(M[:, [i for i, s in enumerate(SETS) if s[f] == v]])), 3) for v in vals})


if __name__ == '__main__':
    cmd, out = sys.argv[1], sys.argv[2]
    if cmd == 'report':
        report(out)
    elif cmd == 'one':
        _load()
        for k in (0, 5):
            print(job((contexts()[int(out)], SETS[k], 0)), flush=True)
    elif cmd == 'run':
        go([(c, s, 0) for c in contexts() for s in SETS], out, int(sys.argv[3]))
    elif cmd == 'verify':                                             # 每種情況：現行、固定最好、該情況最好 ⇒ 換兩組小擾動再跑
        R = [json.loads(x) for x in open(out) if '"pert": 0' in x]; J, _ = cost(R); ks = [KEY(s) for s in SETS]; by = {KEY(s): s for s in SETS}; C = {c['i']: c for c in contexts()}
        M = np.array([[J.get((c, k, 0), np.nan) for k in ks] for c in sorted(C)]); fx = int(np.nanargmin(np.nanmean(M, 0)))
        go([(C[c], by[k], p) for i, c in enumerate(sorted(C)) for k in {ks[0], ks[fx], ks[int(np.nanargmin(M[i]))]} for p in (1, 2)], out, int(sys.argv[3]))
