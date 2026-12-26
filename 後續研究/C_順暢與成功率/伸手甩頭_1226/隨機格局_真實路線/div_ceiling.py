#!/usr/bin/env python3
"""分工的天花板測試，第二版（12/26，Howard「分工在不同環境、障礙物、格局、任務順序下應該不一樣」）。
之前的天花板測試只換權重、減速點、手速，站位用現行規則；這版換「車停哪一側、往哪個方向經過、車頭轉多少」，並隨機產生格局：
  茶几位置與方向、旁邊的椅子（擋住某幾側）、圓柱在桌上的位置、從哪裡來（門口／廚房開口／隨機）、下一站去哪（任務順序）、有沒有人站在抓取位附近。
做法：每種格局先用現行搜尋（cyl_reach_map.select_motm 的條件與代價）列出每一側 × 每個方向代價最低的可行站位，每個都用正式控制器離線實際開一次（TablePickCtrl，受控對象同 cyl_loop.py），量真正的時間。
看什麼：現行規則挑的（代價最低）比 事後挑最好的（＝學得完美）差多少、有沒有現行規則失敗但換一個就成功的。
整趟時間＝開到抓取位前 1.8 m（路長／0.26）＋模擬（到抬起、開始放盒）＋放盒後開到下一站（路長／0.26）。
用法：div.sh scene <編號>（只列站位）／ div.sh one <編號> <第幾個站位> ／ div.sh run <輸出.jsonl> <編號起> <編號迄>（一種格局一個程序）／ report <輸出.jsonl>"""
import json
import math
import os
import re
import sys
import time
import types
import xml.etree.ElementTree as ET

import numpy as np

HERE = '/home/howardchen/masterthesis/evaluation/b_weight'; EV = os.path.dirname(HERE)
BASE = EV + '/experiments/20261121_m8_house_r2w3_scene.json'
TMP = os.environ.get('DIV_TMP', '/tmp/div_scenes'); V_NAV = 0.26; L_PRE = 1.8


def gap(a, b):
    """兩個方盒（俯視）的間隙；重疊 ⇒ 負值。"""
    dx = abs(a['c'][0] - b['c'][0]) - (a['s'][0] + b['s'][0]) / 2; dy = abs(a['c'][1] - b['c'][1]) - (a['s'][1] + b['s'][1]) / 2
    return math.hypot(max(dx, 0), max(dy, 0)) if (dx > 0 or dy > 0) else max(dx, dy)


def write_world(S, f):
    """控制器的淨空核對讀的是世界檔（SDF），不是登錄裡的 furniture ⇒ 家具搬了要一起改，否則會拿原本的茶几位置在擋（12/26 踩過：起步 0.05 秒就被「茶几」停掉）。"""
    raw = re.sub(r'<!--.*?-->', '', open(os.path.join(os.path.dirname(EV), S['world']['path']), encoding='utf-8').read(), flags=re.S); T = ET.ElementTree(ET.fromstring(raw)); w = T.getroot().find('world'); F_ = {x['name']: x for x in S['furniture']}
    for m in list(w.findall('model')):
        if m.find('.//collision/geometry/box') is not None and m.get('name') not in F_ and not m.get('name').startswith(('wall', 'partition')):
            w.remove(m)                                               # 這種格局拿掉的家具
    have = {m.get('name'): m for m in w.findall('model')}
    for n, x in F_.items():
        m = have.get(n)
        if m is None:
            m = ET.SubElement(w, 'model', name=n); ET.SubElement(m, 'pose'); g = ET.SubElement(ET.SubElement(ET.SubElement(ET.SubElement(m, 'link', name='l'), 'collision', name='c'), 'geometry'), 'box'); ET.SubElement(g, 'size')
        m.find('pose').text = '%.4f %.4f %.4f 0 0 0' % tuple(x['c']); m.find('.//collision/geometry/box/size').text = '%.4f %.4f %.4f' % tuple(x['s'])
    T.write(f, encoding='utf-8'); S['world'] = dict(path=f)


def make_scene(i):
    """第 i 種格局：回 (場景檔路徑, 情況 dict)。亂數固定。"""
    r = np.random.default_rng(20261226 + i); S = json.load(open(BASE))
    while True:
        sz = [0.6, 1.1] if r.random() < 0.5 else [1.1, 0.6]
        tab = dict(name='coffee_table', c=[float(r.uniform(-3.2, 3.2)), float(r.uniform(2.0, 6.3)), 0.225], s=[sz[0], sz[1], 0.45])
        if all(gap(tab, w) > 0.35 for w in S['walls']):
            break
    old = next(f for f in S['furniture'] if f['name'] == 'coffee_table'); tab = {**old, **tab}
    keep = [f for f in S['furniture'] if f['name'] != 'coffee_table' and gap(tab, f) > 0.10]      # 跟新位置重疊的家具拿掉；靠近的留著（自然擋住那一側）
    n_ch = int(r.integers(0, 4)); ch = []
    for _ in range(40):
        if len(ch) >= n_ch:
            break
        sd = int(r.integers(0, 4)); g_ = float(r.uniform(0.10, 0.75)); lat = float(r.uniform(-0.5, 0.5)); hx, hy = sz[0] / 2, sz[1] / 2
        p = [(tab['c'][0] - hx - g_ - 0.225, tab['c'][1] + lat), (tab['c'][0] + hx + g_ + 0.225, tab['c'][1] + lat), (tab['c'][0] + lat, tab['c'][1] - hy - g_ - 0.225), (tab['c'][0] + lat, tab['c'][1] + hy + g_ + 0.225)][sd]
        b = dict(old); b.update(name='chair_%d' % len(ch), c=[p[0], p[1], 0.40], s=[0.45, 0.45, 0.80])
        if all(gap(b, x) > 0.05 for x in keep + ch + S['walls']):
            ch.append(b)
    S['furniture'] = keep + ch + [tab]
    e_ = float(r.uniform(0.06, 0.16)); sd = int(r.integers(0, 4)); u = float(r.uniform(-1, 1))                      # 圓柱離某一邊 6–16 cm
    cyl = [(tab['c'][0] - sz[0] / 2 + e_, tab['c'][1] + u * (sz[1] / 2 - 0.08)), (tab['c'][0] + sz[0] / 2 - e_, tab['c'][1] + u * (sz[1] / 2 - 0.08)), (tab['c'][0] + u * (sz[0] / 2 - 0.08), tab['c'][1] - sz[1] / 2 + e_), (tab['c'][0] + u * (sz[0] / 2 - 0.08), tab['c'][1] + sz[1] / 2 - e_)][sd]
    pts = dict(door=(0.5, 0.95), open=(0.0, 7.35), west=(-3.6, 3.0), east=(3.6, 6.2), se=(3.7, 1.6), nw=(-3.6, 7.2)); names = list(pts)
    a, b = r.permutation(len(names))[:2]
    os.makedirs(TMP, exist_ok=True); f = '%s/scene_%03d.json' % (TMP, i); write_world(S, '%s/world_%03d.sdf' % (TMP, i)); json.dump(S, open(f, 'w'), ensure_ascii=False)
    return f, dict(i=i, cyl=[float(x) for x in cyl], start=pts[names[a]], goal=pts[names[b]], start_n=names[a], goal_n=names[b], n_chair=len(ch), tab=tab['c'][:2] + sz, chairs=[c['c'][:2] for c in ch])


def cands(CR, c, b_now, goal, v_g):
    """每一側 × 每個經過方向 × 每個車頭角，代價最低的可行站位（條件與代價同 CR.select_motm）。回 list（依代價由小到大）。"""
    F = CR.route_field(b_now, c); Fg = CR.route_field(np.asarray(goal, float), c); s1 = float(v_g) * CR.MOTM_T_WIN
    ss = np.round(np.arange(CR.MOTM_S0, s1 + 1e-9, CR.MOTM_DS), 4); s_start = CR.MOTM_S0 - 0.40 - float(v_g) * CR.MOTM_T_ARM; J = {}
    for side, d, lat, b in CR.candidates(c):
        if not CR.base_free(b) or d < CR.LINE_DMIN:
            continue
        v = c - b[:2]; dist = float(np.linalg.norm(v))
        if dist < 0.25 or dist > 0.80:
            continue
        for sg in (1.0, -1.0):
            for kh in CR.HEAD_OFFS:
                th_f = float(b[2]); e = sg * np.array([-math.sin(th_f), math.cos(th_f)]); sn = 1.0 if ((math.atan2(e[1], e[0]) - th_f + math.pi) % (2 * math.pi) - math.pi) > 0 else -1.0
                th = th_f + sn * kh; b_ = np.array([b[0], b[1], th]); lb = CR._motm_lb(c, b_, e, th, b_now, goal, F, Fg, s_start, s1, 1.0)
                if lb is not None:
                    J.setdefault((side, sg, round(kh, 2)), []).append((lb, side, d, lat, v / dist, b_, e, th))
    out = []
    for k, L in J.items():
        sg, kh = k[1], k[2]; L.sort(key=lambda z: z[0]); best = None
        for lb, side, d, lat, a, b, e, th in L[:25]:
            if best is not None and lb >= best['cost']:
                break
            for fl in (False, True):
                Tg = CR.grasp_T(c, a, fl); g = CR.ik(Tg, b)
                if g is None:
                    continue
                Tp = Tg.copy(); Tp[:3, 3] -= CR.PRE * np.r_[a, 0.0]; gp = CR.ik(Tp, b)
                if gp is None or not CR.clear_ok(b, gp[0])[0]:
                    continue
                fw = CR._path_ik(Tg, b, e, [x for x in ss if x >= 0], g[0]); bw = CR._path_ik(Tg, b, e, [x for x in ss[::-1] if x <= 0], g[0])
                if fw is None or bw is None:
                    continue
                bs = np.array([b[0] + s_start * e[0], b[1] + s_start * e[1], th]); be = b[:2] + s1 * e; via = CR.route_via(F, bs[:2]); vn = CR.route_via(Fg, be)
                L0, L1 = float(CR.route_len(F, bs)), float(CR.route_len(Fg, be)); cost = lb + 0.02 / max(min(fw[0], bw[0]), 1e-6); p_in = np.asarray(via[-1] if via else b_now[:2], float)[:2]
                if float(np.hypot(*(bs[:2] - p_in))) > 1e-3:
                    cost += CR.LINE_W_YAW * abs((th - math.atan2(bs[1] - p_in[1], bs[0] - p_in[0]) + math.pi) % (2 * math.pi) - math.pi)
                if best is None or cost < best['cost']:
                    best = dict(side=side, sg=sg, kh=round(kh, 2), d=float(d), lat=float(lat), base=[float(x) for x in b], a=[float(x) for x in a], e=[float(x) for x in e], flip=bool(fl), cost=float(cost), q=[float(x) for x in g[0]], sig=float(min(fw[0], bw[0])),
                                bs=[float(x) for x in bs], be=[float(x) for x in be], via=[[float(y) for y in x] for x in (via or [])], vn=[[float(y) for y in x] for x in (vn or [])][::-1], L0=L0, L1=L1)
                break
        if best is not None:
            out.append(best)
    out.sort(key=lambda z: z['cost'])
    return out


BX = None                                                             # 這種格局的方盒（load 填）；平滑會把轉角切進家具旁邊 ⇒ 推回離方盒 ≥0.42 m（導航的膨脹層本來就會擋住）


def push_out(p, d0=0.42):
    p = p.copy()
    for _ in range(6):
        mv = 0.0
        for c, s in BX:
            v = np.maximum(np.abs(p - c[:2]) - np.asarray(s[:2]) / 2, 0.0); d = np.hypot(v[:, 0], v[:, 1]); k = (d < d0) & (d > 1e-6); k[0] = k[-1] = False
            if k.any():
                n = v[k] / d[k, None] * np.sign(p[k] - c[:2]); p[k] += (d0 - d[k])[:, None] * n; mv = max(mv, float((d0 - d[k]).max()))
        if mv < 0.003:
            break
    q = p.copy(); q[1:-1] = (p[:-2] + 2 * p[1:-1] + p[2:]) / 4; return q


def smooth(P, win=0.36, ds=0.02):
    p = np.asarray(P, float); l = np.r_[0.0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]; k = np.r_[True, np.diff(l) > 1e-9]; p, l = p[k], l[k]
    u = np.arange(0.0, l[-1] + 1e-9, ds); r = np.c_[np.interp(u, l, p[:, 0]), np.interp(u, l, p[:, 1])]; h = int(win / ds / 2); o = r.copy()
    for i in range(len(r)):
        w = min(h, i, len(r) - 1 - i); o[i] = r[i - w:i + w + 1].mean(0)
    return o if BX is None else push_out(o)


REPLAN = os.environ.get('DIV_REPLAN', '0') == '1'                     # 12/26 晚：每秒像導航那樣從目前位置重新規劃（到站位的直線通了、比剩下的路短 ⇒ 直接過去）；0＝路徑整趟固定（原行為）。固定路徑在站位旁先繞一圈再回來時，車會停在圈外側


def line_free(p, b):
    """車中心沿直線 p→b 離家具、牆的最近距離。"""
    P = np.asarray(p, float) + np.linspace(0.0, 1.0, max(int(float(np.hypot(*(np.asarray(b) - p))) / 0.03), 2))[:, None] * (np.asarray(b, float) - p); return min(float(np.hypot(*np.maximum(np.abs(P - c[:2]) - np.asarray(s[:2]) / 2, 0.0).T).min()) for c, s in BX)


def sim(Y, CR, cx, cd, ped=None):
    """用正式控制器開一次。回 dict(end, T_all, t_close, t_bm, ...)。ped＝dict(p, r, t0, t1)：站在那裡的人（t0～t1，相對模擬開始）。"""
    C, A = Y.C, Y.A; PK, P, XO, K = C.PK, C.P, C.XO, C.K; PHYS, NPH, DT, DS = P.PHYS, P.NPH, P.DT, P.D_STEPS
    b0 = np.array(cd['base'], float); e = np.array(cd['e'], float); s_ = np.r_[0.0, 0.0]
    ext = 0.0                                                        # 續走點同正式監督節點：抓取底盤位往前 0.35 m＋最遠淨空延伸（≤0.40 m）；夾完或車過了 0.35 m 才換往下一站的路
    for ex_ in np.arange(0.40, -1e-9, -0.05):
        if all(CR.base_clear(np.r_[b0[:2] + s__ * e, b0[2]], CR.PATH_BASE_MARGIN) for s__ in np.arange(0.35, 0.35 + ex_ + 1e-9, 0.05)):
            ext = float(ex_); break
    raw = [cx['start']] + cd['via'] + [cd['bs'][:2], b0[:2].tolist(), (b0[:2] + (0.35 + ext) * e).tolist()]; switched = False
    pth = smooth(raw) if cd.get('pth') is None else np.asarray(cd['pth'], float); sl = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pth, axis=0).T))]; at = lambda d: np.array([np.interp(d, sl, pth[:, k]) for k in (0, 1)])   # noqa: E731
    i0 = int(np.argmin(np.hypot(*(pth - b0[:2]).T))); a0 = max(sl[i0] - L_PRE, 0.0); p0 = at(a0); tg = at(a0 + 0.15) - p0
    q = np.r_[p0, math.atan2(tg[1], tg[0]), cx['qa']]; yaw_h = float(q[2]); s0 = q[3:].copy(); u0 = np.r_[0.24, np.zeros(8)]
    lim = float(cd.get('s_stop', 1e9))                               # 停車夾：抬起前導航目標＝b0（路徑不往下走）
    b0y = b0.copy(); b0y[2] = q[2] + (b0[2] - q[2] + math.pi) % (2 * math.pi) - math.pi
    Tg = np.asarray(CR.grasp_T(np.array(cx['cyl']), np.array(cd['a']), cd['flip']), float); Tg[2, 3] = 0.5386; dist = float(np.hypot(*(p0 - b0[:2]))); Ta = max(4.0, dist / 0.12 + 2.0)
    app = dict(T_grasp=Tg.tolist(), base_goal=[float(x) for x in b0y], T=Ta, T_b=max(1.5, Ta - 1.5), t_l0=max(0.5, Ta - 2.5), flow={**dict(b0=[float(x) for x in b0y], v_cap=float(os.environ.get('PICK_FLOW_V_RUN', '0.10')), r_turn=1.3, r_in=0.4, q_grasp=cd['q']), **cd.get('flow', {})})
    v3 = np.array([0.2775, 0.2775, 1.1327]); fl = {f.name for f in XO.dataclasses.fields(XO.GR.GMPCConfig)}
    kw = dict(N=20, dt=0.05, u_min=-v3, u_max=v3.copy(), a_max=np.array([6.25, 6.25, 25.51]), Q=np.diag([15., 15., 2.]), R=np.diag([2., 2., 1.]), S=np.diag([15., 15., 8.]), Qf=np.diag([75., 75., 10.]), wheel_coupling=True,
              cbf_alpha=3.0, cbf_safe_margin=0.38, cbf_slack_weight=500.0, cbf_eps0_scale=30.0, cbf_danger_thresh=0.4, cbf_Q_min_scale=0.2, cbf_slack_max_scale=20.0, cbf_near_steps=6, cbf_far_stride=1)
    rc = XO.GR.GMPCConfig(**{k_: v_ for k_, v_ in kw.items() if k_ in fl}); rc.cmd_ramp_w = (0.4, 0.6) if XO.BASE_RAMP else None
    rc.wheel_w_max, rc.wheel_a_max = rc.wheel_w_max * XO.WHEEL_FRAC[0], rc.wheel_a_max * XO.WHEEL_FRAC[1]
    src = types.SimpleNamespace(mpc=XO.GR.GMPC(rc), cfg=A.cfg_of('full'), s=s0.copy(), pipe=[u0.copy() for _ in range(DS)], u_prev=u0.copy(), u_last=u0.copy(), lim_lo=np.asarray(XO.LITE6_SAFE.lower, float) + 0.05, lim_hi=np.asarray(XO.LITE6_SAFE.upper, float) - 0.05,
                                nav_in=None, T_WH0=C.Tw, phi_now=math.radians(85), _pool=None, finger_meas=(0.0089, 0.0089), T_rel_stow=K.fk(np.r_[np.zeros(3), q[3:]], 'link_tcp'), T_HE=None, door_end=None)
    c = PK.TablePickCtrl(src, 0.0, app); T0 = c.T_grasp.copy(); f = np.cross([0, 0, 1.0], T0[:3, 2]); f /= np.linalg.norm(f); SP = C.C0.S; al = C.al
    s = s0.copy(); seg = [dict(arm_target=s0.copy(), base_twist=u0[:3].copy()) for _ in range(NPH)]; rows = []; d_arc = a0; end = '逾時'; t_cl = t_bm = None; ep = None; clr = 9.0

    def plant(q_, s1, sn, bt):
        return SP.plant_phys_step(q_, np.asarray(s1, float), np.r_[np.asarray(bt, float), (np.asarray(sn, float) - np.asarray(s1, float)) / PHYS], c.cfg, 1)[0]
    for n in range(int(float(os.environ.get('TSIM', '40')) / PHYS) // NPH):
        if not switched and (c.phase not in ('APPROACH', 'CLOSE', 'CONFIRM') or float((q[:2] - b0[:2]) @ e) >= 0.35):
            switched = True; pth = smooth(np.array([q[:2].tolist()] + [list(x_[:2]) for x_ in cd['vn']] + [list(cx['goal'])])); sl = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pth, axis=0).T))]; d_arc = 0.0
        if REPLAN and n and n % 20 == 0 and c.phase == 'APPROACH' and not switched:
            ib = int(np.argmin(np.hypot(*(pth - b0[:2]).T))); dd = float(np.hypot(*(b0[:2] - q[:2])))
            if dd > 0.12 and sl[ib] - d_arc > dd + 0.10 and line_free(q[:2], b0[:2]) >= 0.42:
                pth = smooth(np.r_[[q[:2]], [b0[:2]], pth[ib + 1:]]); sl = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pth, axis=0).T))]; d_arc = 0.0; lim = lim if lim > 1e8 else float(sl[int(np.argmin(np.hypot(*(pth - b0[:2]).T)))])
        tt = n * NPH * PHYS; tn = tt + NPH * PHYS; w = (sl >= d_arc - 0.05) & (sl <= d_arc + 0.30); ii = np.where(w)[0]; d_arc = max(d_arc, float(sl[ii[np.argmin(np.hypot(*(pth[ii] - q[:2]).T))]])); cap = lim if c.phase in ('APPROACH', 'CLOSE', 'CONFIRM') else 1e9; d_arc = min(d_arc, cap)
        c0, s0_ = math.cos(q[2]), math.sin(q[2]); r = []
        for k in range(XO.N + 1):
            d = at(min(d_arc + V_NAV * k * DT, cap)) - q[:2]; r.append([c0 * d[0] + s0_ * d[1], -s0_ * d[0] + c0 * d[1], (yaw_h - q[2] + math.pi) % (2 * math.pi) - math.pi])
        r = np.array(r); xi = []
        for k in range(XO.N + 1):
            a, b = r[min(k, XO.N - 1)], r[min(k, XO.N - 1) + 1]; dd = (b[:2] - a[:2]) / DT; ca, sa = math.cos(a[2]), math.sin(a[2]); xi += [ca * dd[0] + sa * dd[1], -sa * dd[0] + ca * dd[1], 0.0]
        obs = []
        if ped is not None and ped['t0'] <= tt <= ped['t1']:
            d = np.array(ped['p']) - q[:2]; obs.append([float(c0 * d[0] + s0_ * d[1]), float(-s0_ * d[0] + c0 * d[1]), ped['r'], 0.0, 0.0, float('nan'), 0.0]); clr = min(clr, float(np.hypot(*d)) - 0.30 - ped['r'])
        c.nav_in = dict(t=tn, X_rel=r.ravel().tolist(), xi_ref=xi, obs=obs, u_min0=-0.2775, halted=False, stale=False); c._q_meas = q.copy(); qp, sc = q.copy(), s.copy()
        for x in seg:
            qp = plant(qp, sc, x['arm_target'], x['base_twist']); sc = np.asarray(x['arm_target'], float)
        if Y.BW is not None:
            Y.BW.CTX.update(mode='pick', phase=c.phase, obj='cyl')
        fc = c.finger_cmd if c.finger_cmd is not None else 0.0089; new = []; qj, sj = qp.copy(), sc.copy()
        for k in range(NPH):
            o = c.step(tn + k * PHYS, qj.copy(), math.radians(85), finger_meas=(max(fc, 0.00342),) * 2, finger_force=(2.4, 2.4) if fc < 0.0034 else (0.0, 0.0))
            new.append(dict(arm_target=np.asarray(o['arm_target'], float).copy(), base_twist=np.asarray(o['base_twist'], float).copy())); qj = plant(qj, sj, new[-1]['arm_target'], new[-1]['base_twist']); sj = new[-1]['arm_target']
        for k, x in enumerate(seg):
            ua, s = x['base_twist'], np.asarray(x['arm_target'], float).copy(); cq, sq = math.cos(q[2]), math.sin(q[2]); q = q.copy(); q[:3] += PHYS * np.array([cq * ua[0] - sq * ua[1], sq * ua[0] + cq * ua[1], ua[2]]); q[3:] = q[3:] + al * (s + A.sag(q[3:]) - q[3:])
            d = K.fk(q, 'link_tcp')[:3, 3] - T0[:3, 3]; rows.append(np.r_[tt + k * PHYS, -1000 * d @ T0[:3, 2], 1000 * d @ f, 1000 * d[2], q, ua])
        seg = new
        if c.stop is not None:
            end = '停：' + str(c.stop.get('why', c.stop))[:60]; break
        if c.phase == 'CLOSE' and t_cl is None:
            t_cl = tn
        if c.phase == 'BIN_MOVE':
            t_bm, end = tn, 'ok'; break
    Z = np.array(rows); SS = C.SS; o = dict(end=end, t_close=t_cl, t_bm=t_bm, L_pre=round(float(a0), 3), clr=None if clr > 8 else round(clr, 3), wall_min=None)
    qd = SS._ma(np.diff(Z[:, 7:13], axis=0) / PHYS, SS.SMOOTH_K); Ja = np.sqrt(((np.diff(qd, n=2, axis=0) / PHYS ** 2) ** 2).sum(1)); vb = SS._ma(Z[:, 13:16], SS.SMOOTH_K); Jb = np.sqrt(((np.diff(vb, n=2, axis=0) / PHYS ** 2) ** 2)[:, :2].sum(1))
    o.update(ja=round(float(np.sqrt((Ja ** 2).mean())), 2), jb=round(float(np.sqrt((Jb ** 2).mean())), 2))
    if os.environ.get('DIV_DUMP'):
        np.savez_compressed(os.environ['DIV_DUMP'], Z=Z, b0=b0, pth=pth, ev=json.dumps([x for x in c.events] if hasattr(c, 'events') else [], default=str))
    if t_cl is not None:
        m = (Z[:, 0] <= t_cl) & (Z[:, 1] < 30.0) & (Z[:, 0] >= t_cl - 2.0); o['lat_in'] = round(float(np.abs(Z[m, 2]).max()), 1) if m.any() else None
        m = (Z[:, 0] >= t_cl + 0.45) & (Z[:, 0] <= t_cl + 0.9)
        if m.any():
            o.update(short=round(float(Z[m, 1].max()), 1), lat_mm=round(float(np.abs(Z[m, 2]).max()), 1))
    if t_bm is not None:
        Fg = CR.route_field(np.asarray(cx['goal'], float), np.array(cx['cyl'])); L1 = float(CR.route_len(Fg, q[:2])); L1 = L1 if np.isfinite(L1) else float(sl[-1] - d_arc)
        o.update(L_post=round(L1, 3), T_all=round(a0 / V_NAV + t_bm + L1 / V_NAV, 2)); o['held'] = held(o)
    return o


LAT_OK = float(os.environ.get('DIV_LAT_OK', '10'))                  # 滑進去時左右偏上限（圓柱前 30 mm 內最大值）。Isaac 236 趟：≤8.1 mm 的 96 趟沒有推動圓柱；13 mm 上下的 24 趟有 4 趟推動、1 趟碰倒 ⇒ 取 10


def held(o):
    """夾得住：圓柱中心在指尖後 ≥1.5 mm（目標 7 mm）、滑進去時左右偏 ≤LAT_OK。"""
    return bool(o.get('t_bm') is not None and o.get('short', 99) <= 5.5 and (o.get('lat_in') or 0.0) <= LAT_OK)


def load(i):
    f, cx = make_scene(i); os.environ['M8_SCENE_REG'] = f
    sys.path[:0] = [EV + '/motm_b', EV, HERE]
    import cyl_loop as Y
    if 'DC' not in vars(Y.C):
        Y.C._load()
    import cyl_reach_map as CR
    globals()['BX'] = CR.BOXES
    kn = {n[6:]: (np.round(c_, 3).tolist(), np.round(2 * h_, 3).tolist()) for n, c_, _, h_ in CR.CF.W.PG.static_shapes() if n.startswith('scene:')} if hasattr(CR.CF, 'W') else {n[6:]: (np.round(c_, 3).tolist(), np.round(2 * h_, 3).tolist()) for n, c_, _, h_ in sys.modules['door_wbopt'].PG.static_shapes() if n.startswith('scene:')}
    fu = {x['name']: (np.round(x['c'], 3).tolist(), np.round(x['s'], 3).tolist()) for x in json.load(open(f))['furniture']}
    bad = [n for n in fu if n not in kn or np.abs(np.array(kn[n][0]) - fu[n][0]).max() > 0.002 or np.abs(np.array(kn[n][1]) - fu[n][1]).max() > 0.002] + [n for n in kn if n not in fu and not n.startswith(('wall', 'partition'))]
    assert not bad, '控制器淨空世界與格局不一致：%s' % bad
    L = np.load(EV + '/runs/m8house_d2_unified_602/log.npz')['L']; ev = json.load(open(EV + '/runs/m8house_d2_unified_602/d2_d2w.json'))['events']; t_ = next(x['t'] for x in ev if x['what'] == 'pick_start')
    cx['qa'] = L[int(np.searchsorted(L[:, 0], t_)), 4:10].copy()
    return Y, CR, cx


def one_scene(i, v_g=0.10, peds=False):
    """一種格局：列站位、全部開一次。回結果列表。"""
    t0 = time.time(); Y, CR, cx = load(i); c = np.array(cx['cyl']); st = np.r_[np.array(cx['start'], float), math.atan2(c[1] - cx['start'][1], c[0] - cx['start'][0])]
    if not CR.base_clear(st, 0.05) or not CR.base_clear(np.r_[np.array(cx['goal'], float), 0.0], 0.05):
        return [dict(i=i, skip='起點或下一站被家具擋住')]
    K_ = cands(CR, c, st, np.array(cx['goal'], float), v_g); t1 = time.time()
    if not K_:
        return [dict(i=i, skip='沒有可行站位', **{k: cx[k] for k in ('start_n', 'goal_n', 'n_chair', 'tab', 'cyl')})]
    seen, out, use = {}, [], []
    for j, cd in enumerate(K_):                                       # 每個（側、方向）留代價最低的兩個車頭角
        k = (cd['side'], cd['sg'])
        if seen.get(k, 0) >= int(os.environ.get('DIV_HEADS', '2')):
            continue
        seen[k] = seen.get(k, 0) + 1; w = time.time(); use.append((j, cd))
        try:
            o = sim(Y, CR, cx, cd)
        except Exception as x:                                        # noqa: BLE001
            import traceback
            o = dict(end='例外 ' + repr(x)[:120], tb=traceback.format_exc()[-300:])
        out.append(dict(i=i, rank=j, side=cd['side'], sg=cd['sg'], kh=cd['kh'], cost=round(cd['cost'], 3), L0=round(cd['L0'], 2), L1=round(cd['L1'], 2), sig=round(cd['sig'], 3), base=[round(x, 3) for x in cd['base']], start=cx['start_n'], goal=cx['goal_n'], n_chair=cx['n_chair'], wall=round(time.time() - w, 1), t_sel=round(t1 - t0, 1), **o))
        print(json.dumps(out[-1], ensure_ascii=False), flush=True)
    r0 = next((r for r in out if r.get('t_close')), None)
    if peds and r0 is not None and r0['rank'] == use[0][0]:           # 有人站到現行規則選好的站位上（選好之後才走過來，選位時不知道）
        g = np.random.default_rng(777 + i); Tr = r0['L_pre'] / V_NAV + r0['t_close']; dur = float(g.uniform(3, 15)); w0, w1 = Tr - 9.0, Tr + dur   # 人在機器人還有約 9 秒才到時站上去（看得到他），原定閉爪時刻之後再站 dur 秒
        for j, cd in use:
            w = time.time(); a0 = next(r['L_pre'] for r in out if r['rank'] == j and not r.get('ped')) / V_NAV
            try:
                o = sim(Y, CR, cx, cd, ped=dict(p=use[0][1]['base'][:2], r=0.25, t0=w0 - a0, t1=w1 - a0))
            except Exception as x:                                    # noqa: BLE001
                o = dict(end='例外 ' + repr(x)[:120])
            out.append(dict(i=i, ped=1, dur=round(dur, 1), rank=j, side=cd['side'], sg=cd['sg'], kh=cd['kh'], cost=round(cd['cost'], 3), start=cx['start_n'], goal=cx['goal_n'], n_chair=cx['n_chair'], wall=round(time.time() - w, 1), **o))
            print(json.dumps(out[-1], ensure_ascii=False), flush=True)
    return out


def report(f, ped=0):
    R = [json.loads(x) for x in open(f)]; sk = [r for r in R if r.get('skip')]; R = [r for r in R if not r.get('skip') and bool(r.get('ped')) == bool(ped)]; G = {}
    for r in R:
        G.setdefault(r['i'], []).append(r)
    ok = lambda r: r['end'] == 'ok' and held(r)                     # noqa: E731
    n = len(G); print('格局 %d 種（另 %d 種不能用：%s）' % (n, len(sk), '、'.join('%d %s' % (r['i'], r['skip']) for r in sk[:8])))
    rule = {i: min(g, key=lambda r: r['rank']) for i, g in G.items()}; best = {i: min([r for r in g if ok(r)], key=lambda r: r['T_all'], default=None) for i, g in G.items()}
    print('現行規則挑的成功 %d/%d；至少有一個站位成功 %d/%d' % (sum(ok(r) for r in rule.values()), n, sum(b is not None for b in best.values()), n))
    D = [(i, rule[i], best[i]) for i in G if ok(rule[i]) and best[i] is not None]
    if D:
        d = np.array([a['T_all'] - b['T_all'] for _, a, b in D]); print('兩邊都成功 %d 種：現行 %.1f s，最好 %.1f s，差平均 %.2f s（中位 %.2f，最大 %.2f）；手臂急動 %.2f／%.2f' % (len(D), np.mean([a['T_all'] for _, a, _ in D]), np.mean([b['T_all'] for _, _, b in D]), d.mean(), np.median(d), d.max(), np.mean([a['ja'] for _, a, _ in D]), np.mean([b['ja'] for _, _, b in D])))
        print('現行規則挑的就是最好的：%d/%d 種' % (sum(a['rank'] == b['rank'] for _, a, b in D), len(D)))
    for i in sorted(G):
        a, b = rule[i], best[i]; print('%3d %s→%s 椅 %d ｜現行 %s%+d 車頭%.1f %s %s ｜最好 %s ｜可選 %d 成功 %d' % (i, a['start'], a['goal'], a['n_chair'], a['side'], a['sg'], a['kh'], a.get('T_all'), a['end'] if not ok(a) else 'ok', '—' if b is None else '%s%+d 車頭%.1f %.1f' % (b['side'], b['sg'], b['kh'], b['T_all']), len(G[i]), sum(ok(r) for r in G[i])))


if __name__ == '__main__':
    m = sys.argv[1]
    if m == 'scene':
        Y, CR, cx = load(int(sys.argv[2])); c = np.array(cx['cyl']); t = time.time(); st = np.r_[np.array(cx['start'], float), 0.0]; print({k: v for k, v in cx.items() if k != 'qa'})
        for j, k in enumerate(cands(CR, c, st, np.array(cx['goal'], float), 0.10)):
            print(j, k['side'], int(k['sg']), k['kh'], round(k['cost'], 2), 'L0 %.2f L1 %.2f σ %.3f' % (k['L0'], k['L1'], k['sig']), np.round(k['base'], 2).tolist())
        print('選位 %.1f s' % (time.time() - t))
    elif m == 'run':
        out = sys.argv[2]
        for i in range(int(sys.argv[3]), int(sys.argv[4]) + 1):
            r_ = one_scene(i, peds=os.environ.get('PEDS') == '1')
            with open(out, 'a') as f_:
                for o_ in r_:
                    f_.write(json.dumps(o_, ensure_ascii=False) + '\n')
            break                                                     # 場景檔在匯入時讀一次 ⇒ 一個程序一種格局（div.sh 逐一開）
    else:
        print('== 沒有人'); report(sys.argv[2]); print('\n== 有人站在現行規則選好的位置上'); report(sys.argv[2], 1)
