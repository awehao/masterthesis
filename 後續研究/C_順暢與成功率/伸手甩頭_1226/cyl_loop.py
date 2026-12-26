#!/usr/bin/env python3
"""夾茶几圓柱的離線閉迴路（12/26）：手往前滑進去跨過圓柱時為什麼左右偏 5～20 mm、怎麼改（Isaac 第 380 趟推倒圓柱）。
起點、行走路線、抓取目標取自 Isaac 實跑（接近圓柱那一刻的車、手臂狀態；路線＝那趟車子實際走過的線）；控制器＝正式的 TablePickCtrl，受控對象同 arm_parts.py（手臂慢半拍＋隨姿勢變的下垂、底盤照命令走）。不放行人。
左右偏＝手指開合方向（水平、垂直於往前滑的方向）；手指張開 8.9 mm，兩側各約 5 mm 空隙。
AFTER=1＝合爪後繼續到抬起、帶往收納盒 1 s（量合爪時車速、手的偏差）。
模式：base 現行；stuck 從 Isaac 卡住的狀態開始、車子被茶几擋住不能再靠近，看手能不能自己補到位；fade 姿勢參考在併到抓取線時淡出（同抽屜把手的做法）；near 滑進去時手的追蹤權重 ×4；fn 兩個都用；noq 整段不用姿勢參考（只看原因）。
用法：[CFG=O|C16|C17] cyl_loop.sh one <趟> <模式,…> ／ run <輸出.jsonl> <工作數> <趟,趟…> <模式,…> ／ report <輸出.jsonl>"""
import json
import math
import os
import sys
import time
import types

import numpy as np

import coord_ceiling as C
import arm_parts as A

E = C.E
BW = None
AFTER = os.environ.get('AFTER', '0') == '1'                           # 1＝合爪後繼續跑到抬起、帶往收納盒 1 s，量那幾段的車速與手的偏差
if os.environ.get('B_W_POLICY'):
    from b_weight import weights as BW                                # noqa: E402
if BW is not None and os.environ.get('KS'):                            # 試驗：伸手到抬起段，手臂「動作變化」的權重倍率另設（原本和「手臂速度」共用 ka）
    _sa0 = BW.scaled_arm

    def _sa(arm, m):
        a = _sa0(arm, m)
        if a is not None and a.get('mode') == 'active' and BW.CTX.get('phase') in ('APPROACH', 'CLOSE', 'CONFIRM', 'LIFT', 'VERIFY'):
            a['w_s'] = float(arm['w_s']) * float(os.environ['KS'])
        return a
    BW.scaled_arm = _sa


def seg_of(N):
    D = E + '/runs/m8house_d2_unified_%d/' % N
    ev = json.load(open(D + 'd2_d2w.json'))['events']; L = np.load(D + 'log.npz')['L']; t = L[:, 0]
    ps = [e for e in ev if e['what'] == 'pick_start'][0]; ap = [e for e in ev if e['what'] == 'pick_app' and e['t'] <= ps['t'] and 'flow' in e['app']][-1]['app']
    tc = [e['t'] for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'CLOSE' and e['t'] > ps['t']]; tl = [e['t'] for e in ev if e['what'] == 'pick_line_start' and e['t'] > ps['t']]
    tc = min(tc[0] if tc else 1e9, tl[0] + (12.0 if os.environ.get('PATH_END') == '1' else 3.0) if tl else 1e9)   # 沒閉爪（逾時）或閉爪很晚的趟：路線取到開始往前滑後 3 s（PATH_END=1：12 s，含車子最後停下的位置）
    i, j = int(np.searchsorted(t, ps['t'])), int(np.searchsorted(t, tc + (9.0 if AFTER else 0.0)))   # AFTER：路線多取夾完後 9 s
    return dict(q=L[i, 1:10].copy(), s=L[i, 10:16].copy(), u=L[i, 16:19].copy(), path=L[i:j + 1, 1:3].copy(), app=ap, Tg=ps['T_grasp'], T=float(tc - ps['t']))


def smooth_path(xy, win=0.30, ds=0.02):
    """規劃路徑（5 cm 格點折線）→ 每 2 cm 一點、0.3 m 視窗平均。"""
    p = np.asarray(xy, float); l = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]; k = np.r_[True, np.diff(l) > 1e-9]; p, l = p[k], l[k]
    if len(p) < 2 or l[-1] < 0.1:
        return None
    u = np.arange(0.0, l[-1] + 1e-9, ds); r = np.c_[np.interp(u, l, p[:, 0]), np.interp(u, l, p[:, 1])]; h = int(win / ds / 2); o = r.copy()
    for i in range(len(r)):
        w = min(h, i, len(r) - 1 - i); o[i] = r[i - w:i + w + 1].mean(0)
    return o


def join_plan(pl, p):
    """the planner always starts from the car: replace the first 0.15 m after the nearest point by the car's position, then smooth."""
    i = int(np.argmin(np.hypot(*(pl - np.asarray(p, float)).T))); j = min(i + 7, len(pl) - 1)
    r = smooth_path(np.vstack([np.asarray(p, float)[None], pl[j:]]), win=0.40)
    return pl if r is None else r


def plans_of(N):
    """那趟夾圓柱前後的規劃路徑：合爪前的（相對 pick_start 的時刻）、合爪後的（相對合爪的時刻）。"""
    D = E + '/runs/m8house_d2_unified_%d/' % N; P = json.load(open(D + 'ros_plans.json')); ev = json.load(open(D + 'd2_d2w.json'))['events']
    a = next(x['t'] for x in ev if x['what'] == 'pick_start'); c = next(x['t'] for x in ev if x['what'] == 'pick_phase' and x.get('phase') == 'CLOSE' and x['t'] > a)
    A_ = [(p['t'] - a, smooth_path(p['xy'])) for p in P if a - 1.5 <= p['t'] <= c]; B_ = [(p['t'] - c, smooth_path(p['xy'])) for p in P if c < p['t'] <= c + 12]
    return [x for x in A_ if x[1] is not None], [x for x in B_ if x[1] is not None]


def stuck_state(N):
    """那趟卡住時（開始往前滑後 8 s）的車、手臂狀態。"""
    D = E + '/runs/m8house_d2_unified_%d/' % N
    ev = json.load(open(D + 'd2_d2w.json'))['events']; L = np.load(D + 'log.npz')['L']; t = L[:, 0]
    i = int(np.searchsorted(t, [e['t'] for e in ev if e['what'] == 'pick_line_start'][0] + 8.0))
    return L[i, 1:10].copy(), L[i, 10:16].copy()


def run(N, mode):
    PK, P, XO, K = C.PK, C.P, C.XO, C.K
    PHYS, NPH, DT, DS = P.PHYS, P.NPH, P.DT, P.D_STEPS
    g = seg_of(N); q, s0, u0 = g['q'].copy(), g['s'].copy(), np.r_[g['u'], np.zeros(6)]; app = dict(g['app'])
    if os.environ.get('VCAP'):                                        # 抓取點附近的車速上限改成這個值（m/s；那趟實跑是 0.10）
        app['flow'] = dict(app['flow'], v_cap=float(os.environ['VCAP']))
    # 路線：那趟車子實際走過的點，每 2 cm 一點，終點沿最後方向再延長 0.6 m
    pth = [g['path'][0]]
    for p in g['path']:
        if np.hypot(*(p - pth[-1])) > 0.02:
            pth.append(p)
    pth = np.array(pth); e_ = pth[-1] - pth[max(len(pth) - 8, 0)]; e_ /= np.linalg.norm(e_); pth = np.vstack([pth, pth[-1] + np.outer(np.arange(1, 31) * 0.02, e_)]) if os.environ.get('PATH_END', '0') != '1' else pth   # PATH_END=1：導航參考停在那趟車子停下的地方（不再往前走）
    sl = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pth, axis=0).T))]; at = lambda d: np.array([np.interp(d, sl, pth[:, k]) for k in (0, 1)])   # noqa: E731 （pth、sl 換掉時跟著換）
    if mode == 'stuck':                                               # 從卡住的狀態開始、底盤參考就停在那裡：看手能不能自己補到位（門檻 5 mm）
        q, s0 = stuck_state(N); u0 = np.zeros(9); pth = np.array([q[:2], q[:2] + 1e-4]); sl = np.array([0.0, 1.4e-4])
    bg = np.array(app['base_goal'], float); Tg = K.fk(np.r_[bg, np.array(app['flow']['q_grasp'], float)], 'link_tcp').copy(); Tg[:3, 3] = np.array(g['Tg']) - PK.GRASP_DEPTH * Tg[:3, 2]
    app['T_grasp'] = Tg.tolist()
    v3 = np.array([0.2775, 0.2775, 1.1327]); fl = {f.name for f in XO.dataclasses.fields(XO.GR.GMPCConfig)}
    kw = dict(N=20, dt=0.05, u_min=-v3, u_max=v3.copy(), a_max=np.array([6.25, 6.25, 25.51]), Q=np.diag([15., 15., 2.]), R=np.diag([2., 2., 1.]), S=np.diag([15., 15., 8.]), Qf=np.diag([75., 75., 10.]), wheel_coupling=True,
              cbf_alpha=3.0, cbf_safe_margin=0.38, cbf_slack_weight=500.0, cbf_eps0_scale=30.0, cbf_danger_thresh=0.4, cbf_Q_min_scale=0.2, cbf_slack_max_scale=20.0, cbf_near_steps=6, cbf_far_stride=1)
    rc = XO.GR.GMPCConfig(**{k_: v_ for k_, v_ in kw.items() if k_ in fl}); rc.cmd_ramp_w = (0.4, 0.6) if XO.BASE_RAMP else None
    rc.wheel_w_max, rc.wheel_a_max = rc.wheel_w_max * XO.WHEEL_FRAC[0], rc.wheel_a_max * XO.WHEEL_FRAC[1]
    src = types.SimpleNamespace(mpc=XO.GR.GMPC(rc), cfg=A.cfg_of('G' if os.environ.get('ARM_GRAV_BIAS') == '1' else 'full'), s=s0.copy(), pipe=[u0.copy() for _ in range(DS)], u_prev=u0.copy(), u_last=u0.copy(),
                                lim_lo=np.asarray(XO.LITE6_SAFE.lower, float) + 0.05, lim_hi=np.asarray(XO.LITE6_SAFE.upper, float) - 0.05, nav_in=None, T_WH0=C.Tw, phi_now=math.radians(85), _pool=None,
                                finger_meas=(0.0089, 0.0089), T_rel_stow=K.fk(np.r_[np.zeros(3), q[3:]], 'link_tcp'), T_HE=None, door_end=None)
    c = PK.TablePickCtrl(src, 0.0, app)
    if mode == 'stuck':
        c._bp, c._t_arr, c._t_line0, c._soft_t0 = 1.0, -5.0, -5.0, -5.0; c._jq0 = np.asarray(app['flow']['q_grasp'], float) + 0.5; c._jqg = np.asarray(app['flow']['q_grasp'], float).copy(); c._flow_vc = lambda qp: 1e-4   # 車子被茶几擋住（避碰限制）⇒ 不能再靠近
    if mode in ('fade', 'fn'):
        def wq():
            b = PK.XE.minjerk(min(max(getattr(c, '_bp', 0.0), 0.0), 1.0))[0]; gm = PK.XE.minjerk(min(max((b - PK.JB_G0) / (1.0 - PK.JB_G0), 0.0), 1.0))[0]
            return max(PK.JB_WQ * (1.0 - gm), 0.02)
        c._jb_wq = wq
    if mode == 'noq':
        c._jb_wq = lambda: 0.02
    if mode in ('near', 'fn'):
        w0 = c._wp_app; c._wp_app = lambda: w0() * (1.0 if getattr(c, '_t_line0', None) is None else 1.0 + 3.0 * min((c.t - c._t_line0) / 0.3, 1.0))
    T0 = c.T_grasp.copy(); f = np.cross([0, 0, 1.0], T0[:3, 2]); f /= np.linalg.norm(f)
    phs = []; t_bm = None; PL = plans_of(N) if AFTER else None; pth0 = None
    s = s0.copy(); rows = []; d_arc = 0.0; end = None; yaw_h = float(q[2]); al = C.al; t_cl = None; ep = None
    SP = C.C0.S; seg = [dict(arm_target=s0.copy(), base_twist=u0[:3].copy()) for _ in range(NPH)]; halted = False

    def plant_model(q_, s_, sn, bt):
        return SP.plant_phys_step(q_, np.asarray(s_, float), np.r_[np.asarray(bt, float), (np.asarray(sn, float) - np.asarray(s_, float)) / PHYS], c.cfg, 1)[0]
    for n in range(int((10 if mode == "stuck" else float(os.environ.get("TSIM","25"))) / PHYS) // NPH):
        tt = n * NPH * PHYS; tn = tt + NPH * PHYS
        if AFTER:                                                     # 換成此刻最新的規劃路徑
            U = PL[0] if t_cl is None else (PL[1] or PL[0]); tq = tt if t_cl is None else tt - t_cl; w_ = [x for x in U if x[0] <= tq] or ([PL[0][-1]] if t_cl is not None else U[:1])
            if w_[-1][1] is not pth0:
                pth0 = w_[-1][1]; pth = join_plan(pth0, q[:2]) if os.environ.get('PLAN_FROM_CAR', '1') == '1' else pth0; sl = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pth, axis=0).T))]; d_arc = float(sl[np.argmin(np.hypot(*(pth - q[:2]).T))])
        w = (sl >= d_arc - 0.05) & (sl <= d_arc + 0.30); ii = np.where(w)[0]; d_arc = max(d_arc, float(sl[ii[np.argmin(np.hypot(*(pth[ii] - q[:2]).T))]]))
        c0, s0_ = math.cos(q[2]), math.sin(q[2]); r = []
        for k in range(XO.N + 1):
            d = at(d_arc + 0.26 * k * DT) - q[:2]; r.append([c0 * d[0] + s0_ * d[1], -s0_ * d[0] + c0 * d[1], (yaw_h - q[2] + math.pi) % (2 * math.pi) - math.pi])
        r = np.array(r); xi = []
        for k in range(XO.N + 1):
            a, b = r[min(k, XO.N - 1)], r[min(k, XO.N - 1) + 1]; dd = (b[:2] - a[:2]) / DT; ca, sa = math.cos(a[2]), math.sin(a[2]); xi += [ca * dd[0] + sa * dd[1], -sa * dd[0] + ca * dd[1], 0.0]
        c.nav_in = dict(t=tn, X_rel=r.ravel().tolist(), xi_ref=xi, obs=[], u_min0=-0.2775, halted=False, stale=False)
        c._q_meas = q.copy(); qp, sc = q.copy(), s.copy()
        if os.environ.get('ARM_GRAV_BIAS') == '1':
            c.cfg.arm_model.bias = np.asarray(c.cfg.arm_model.alpha, float) * (A.D_HAT + A.grav(q[3:]) - A.grav(A.Q_HAT))
        for x in seg:
            qp = plant_model(qp, sc, x['arm_target'], x['base_twist']); sc = np.asarray(x['arm_target'], float)
        if BW is not None:
            BW.CTX.update(mode='pick', phase=c.phase, obj='cyl')          # 分物件權重（candidate_b_weight2）照正式程式每拍告知段落
        fc = c.finger_cmd if c.finger_cmd is not None else 0.0089; new = []; qj, sj = qp.copy(), sc.copy()
        for k in range(NPH):
            o = c.step(tn + k * PHYS, qj.copy(), math.radians(85), finger_meas=(max(fc, 0.00342),) * 2 if AFTER else (max(fc, 0.004),) * 2, finger_force=(2.4, 2.4) if (AFTER and fc < 0.0034) else (0.0, 0.0))
            new.append(dict(arm_target=np.asarray(o['arm_target'], float).copy(), base_twist=np.asarray(o['base_twist'], float).copy()))
            qj = plant_model(qj, sj, new[-1]['arm_target'], new[-1]['base_twist']); sj = new[-1]['arm_target']
        for k, x in enumerate(seg):
            ua, s = x['base_twist'], np.asarray(x['arm_target'], float).copy(); cq, sq = math.cos(q[2]), math.sin(q[2]); q = q.copy()
            q[:3] += PHYS * np.array([cq * ua[0] - sq * ua[1], sq * ua[0] + cq * ua[1], ua[2]]); q[3:] = q[3:] + al * (s + A.sag(q[3:]) - q[3:])
            d = K.fk(q, 'link_tcp')[:3, 3] - T0[:3, 3]; rows.append(np.r_[tt + k * PHYS, -1000 * d @ T0[:3, 2], 1000 * d @ f, 1000 * d[2], q, ua])
        seg = new
        if c.stop is not None:
            end = '停：' + str(c.stop)[:80]; break
        phs += [c.phase] * NPH
        if c.phase == 'CLOSE' and t_cl is None:
            t_cl = tn; end = 'ok'
            if not AFTER:
                break
        if AFTER and c.phase == 'BIN_MOVE':
            t_bm = t_bm or tn
            if tn - t_bm >= 1.0:
                break
    Z = np.array(rows); ev = c.events; ls = [x for x in ev if x['what'] == 'pick_line_start']; lw = [x for x in ev if x['what'] == 'pick_lat_wait']
    if os.environ.get('TRAJ'):
        np.save('%s/cyl_%s_%d_%s.npy' % (os.environ['TRAJ'], os.environ.get('CFG', 'C17'), N, mode), Z)
    tl = ls[-1]['t'] if ls else None; m = Z[Z[:, 0] >= tl] if tl is not None else Z[-1:]                              # 滑進去那段
    at_ = lambda mm: next((round(float(z[2]), 1) for z in m if z[1] <= mm), None)                                       # noqa: E731 前面剩 mm 時的左右偏
    SS = C.SS; qd = SS._ma(np.diff(Z[:, 7:13], axis=0) / PHYS, SS.SMOOTH_K); Ja = np.sqrt(((np.diff(qd, n=2, axis=0) / PHYS ** 2) ** 2).sum(1))
    vb = SS._ma(Z[:, 13:16], SS.SMOOTH_K); Jb = np.sqrt(((np.diff(vb, n=2, axis=0) / PHYS ** 2) ** 2)[:, :2].sum(1))
    near = m[(m[:, 1] < 30.0)] if len(m) else m
    if AFTER:
        ph = np.array((phs + [''] * len(Z))[:len(Z)]); vw = np.hypot(*np.diff(Z[:, 4:6], axis=0, prepend=Z[:1, 4:6]).T) / PHYS; ex = dict(t_bin=t_bm)
        for p_ in ('CLOSE', 'CONFIRM', 'LIFT', 'VERIFY', 'BIN_MOVE'):
            w_ = ph == p_
            if w_.any():
                ex['v_' + p_] = round(float(vw[w_].mean()), 3); ex['d_' + p_] = round(1e3 * float(vw[w_].sum() * PHYS), 0)
        w_ = (ph == 'CLOSE') | (ph == 'CONFIRM')
        if w_.any():
            i0 = int(np.argmax(ph == 'CLOSE')); ZZ = Z[w_]; ex.update(b0_close=round(float(np.hypot(*(Z[i0, 4:6] - bg[:2]))), 3), side_hold=round(float(np.abs(ZZ[:, 2]).max()), 1), along_hold=round(float(np.abs(ZZ[:, 1]).max()), 1), dz_hold=round(float(np.abs(ZZ[:, 3]).max()), 1),
                                                                      drift=round(float(np.linalg.norm(ZZ[:, 1:4] - ZZ[0, 1:4], axis=1).max()), 1), qd_hold=round(float(np.abs(np.diff(ZZ[:, 7:13], axis=0) / PHYS).max()), 2))
        k_ = max(i0 - int(3.0 / PHYS), 0) if w_.any() else 0; ex['vmin'] = round(float(SS._ma(np.c_[vw, vw], SS.SMOOTH_K)[k_:, 0].min()), 3)      # 合爪前 3 s 到最後的最低車速
    else:
        ex = {}
    return dict(**ex, end=end or '逾時', T=t_cl, T_isaac=round(g['T'], 2), slide=None if (tl is None or t_cl is None) else round(t_cl - tl, 2), side0=round(float(m[0, 2]), 1), s55=at_(55), s30=at_(30), s15=at_(15), side_end=round(float(Z[-1, 2]), 1),
                along_end=round(float(Z[-1, 1]), 1), dz_end=round(float(Z[-1, 3]), 1), side_max30=round(float(np.abs(near[:, 2]).max()), 1) if len(near) else None, wait=bool(lw), ja=round(float(np.sqrt((Ja ** 2).mean())), 2), jb=round(float(np.sqrt((Jb ** 2).mean())), 2), qpk=round(float(np.abs(qd).max()), 2))


def job(a):
    N, mode = a
    if 'DC' not in vars(C):
        C._load()
    w = time.time()
    try:
        o = run(N, mode)
    except Exception as x:                                            # noqa: BLE001
        import traceback
        o = dict(end='例外 ' + repr(x)[:160], tb=traceback.format_exc()[-400:])
    return dict(run=N, mode=mode, cfg=os.environ.get('CFG', 'C17'), tag=os.environ.get('TAG_', ''), wall=round(time.time() - w, 1), **o)


def report(f):
    R = [json.loads(x) for x in open(f)]; ms = list(dict.fromkeys((r['cfg'], r['mode']) for r in R))
    print('| 版本、做法 | 趟 | 夾到 | 剩 30 mm 時左右偏（中位／最大）mm | 剩 15 mm | 閉爪時 | 滑進去 s | 接近全程 s | 手臂急動 | 底盤急動 |\n|---|---|---|---|---|---|---|---|---|---|')
    for k in ms:
        x = [r for r in R if (r['cfg'], r['mode']) == k]; o = [r for r in x if r['end'] == 'ok']
        v = lambda n: np.abs([r[n] for r in o if r.get(n) is not None]); md = lambda n: '%.1f／%.1f' % (np.median(v(n)), v(n).max()) if len(v(n)) else '—'   # noqa: E731
        me = lambda n: '%.2f' % np.mean([r[n] for r in o if r.get(n) is not None]) if o else '—'                                                             # noqa: E731
        print('| %s %s | %d | %d | %s | %s | %s | %s | %s | %s | %s |' % (k[0], k[1], len(x), len(o), md('s30'), md('s15'), md('side_end'), me('slide'), me('T'), me('ja'), me('jb')))


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'one':
        for m_ in sys.argv[3].split(','):
            print(json.dumps(job((int(sys.argv[2]), m_)), ensure_ascii=False), flush=True)
    elif cmd == 'run':
        import multiprocessing as mp
        out, jobs, Ns, Ms = sys.argv[2], int(sys.argv[3]), [int(x) for x in sys.argv[4].split(',')], sys.argv[5].split(',')
        cf = os.environ.get('CFG', 'C17'); done = {(r['run'], r['mode'], r['cfg']) for r in map(json.loads, open(out))} if os.path.exists(out) else set()
        J = [(n, m) for n in Ns for m in Ms if (n, m, cf) not in done]
        with mp.get_context('fork').Pool(jobs) as Po, open(out, 'a') as f_:
            for o_ in Po.imap_unordered(job, J):
                f_.write(json.dumps(o_, ensure_ascii=False) + '\n'); f_.flush()
        report(out)
    else:
        report(sys.argv[2])
