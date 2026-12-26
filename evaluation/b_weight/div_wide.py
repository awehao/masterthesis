#!/usr/bin/env python3
"""分工天花板測試第三版（12/26）：放寬「怎麼配合」的範圍，看現行規則找不到站位的格局能不能夾得到、找得到的格局能不能更快。
現行規則只有一種配合：沿桌邊直線經過（1.2 m 長的淨空）、面桌、離桌邊 0.46–0.53 m。這裡把分工改成連續的五個量：
  車停／經過的位置（離圓柱多遠、從哪一側）、車頭方向、手從哪個方向伸、經過時的車速（0.01＝停住、0.10、0.19）；路徑＝導航路線直接穿過該位置（不畫經過線）。
做法：每種格局隨機取樣 n 組 → 幾何核對（車身淨空、走得到、手臂到得了、不碰東西、經過窗內都到得了）→ 依估計時間排序 → 取前幾個差異夠大的，用正式控制器離線實際開一次。
用法：DIV_TMP=… div.sh（見 div_wide.sh）：div_wide.py run <輸出.jsonl> <編號> ／ report <輸出.jsonl> <現行規則的 r24.jsonl>"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import div_ceiling as D                                              # noqa: E402
N_SAMP = int(os.environ.get('WIDE_N', '1200')); K_SIM = int(os.environ.get('WIDE_K', '5')); V_SET = (0.01, 0.10, 0.19); wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi   # noqa: E731


def t_slow(v, a=0.25):
    """經過時降到 v、維持 1.9 s（閉爪窗）再加速回去，比一路 0.26 多花的時間。"""
    dv = max(D.V_NAV - v, 0.0); return 1.9 * dv / D.V_NAV + dv * dv / (a * D.V_NAV)


def wide(CR, cx, n=N_SAMP, seed=0):
    c = np.array(cx['cyl']); st = np.array(cx['start'], float); go = np.array(cx['goal'], float); F = CR.route_field(st, c); Fg = CR.route_field(go, c); g = np.random.default_rng(5000 + seed); out = []; cnt = dict(n=n, base=0, route=0, ik=0, pre=0, win=0)
    C_ = [(x, y) for x in np.arange(-0.70, 0.701, 0.03) for y in np.arange(-0.70, 0.701, 0.03) if 0.42 <= math.hypot(x, y) <= 0.70 and CR.base_clear(np.r_[c[0] + x, c[1] + y, 0.0], CR.PATH_BASE_MARGIN) and np.isfinite(CR.route_len(F, c + [x, y])) and np.isfinite(CR.route_len(Fg, c + [x, y]))]
    cnt['cells'] = len(C_); cnt['rho_min'] = round(min((math.hypot(*z) for z in C_), default=9.0), 2)      # 車站得下、走得到、手臂可能搆得到（≤0.70 m）的格子；先挑格子再抽姿勢（均勻亂抽只有 5% 落在這圈）
    for _ in range(n if C_ else 0):
        x_, y_ = C_[int(g.integers(len(C_)))]; b_ = c + [x_ + float(g.uniform(-0.015, 0.015)), y_ + float(g.uniform(-0.015, 0.015))]; brg = math.atan2(c[1] - b_[1], c[0] - b_[0]); rho = float(np.hypot(*(c - b_))); v = V_SET[int(g.integers(3))]
        psi = wrap(brg + float(g.uniform(-1.2, 1.2))); a = np.array([math.cos(psi), math.sin(psi)]); th = wrap(brg + float(g.uniform(-1.75, 1.75))); b = np.array([b_[0], b_[1], th])
        if not CR.base_clear(b, CR.PATH_BASE_MARGIN):
            continue
        cnt['base'] += 1; L0, L1 = CR.route_len(F, b), CR.route_len(Fg, b)
        if not (np.isfinite(L0) and np.isfinite(L1)):
            continue
        cnt['route'] += 1; got = None
        for fl in (False, True):
            Tg = CR.grasp_T(c, a, fl); r = CR.ik(Tg, b)
            if r is None:
                continue
            Tp = Tg.copy(); Tp[:3, 3] -= CR.PRE * np.r_[a, 0.0]; rp = CR.ik(Tp, b)
            if rp is None or not CR.clear_ok(b, rp[0])[0] or not CR.clear_ok(b, r[0])[0] or not CR.arm_over_table_ok(b, r[0]):
                continue
            if got is None or r[2] > got[1][2]:
                got = (fl, r, Tg)
        if got is None:
            continue
        cnt['ik'] += 1; fl, r, Tg = got; vi, vo = CR.route_via(F, b[:2]) or [], (CR.route_via(Fg, b[:2]) or [])[::-1]; raw = [st.tolist()] + vi + [b[:2].tolist()] + vo + [go.tolist()]
        stop = v < 0.05; Pi = D.smooth([st.tolist()] + vi + [b[:2].tolist()]) if stop else None; P = np.r_[Pi, D.smooth([b[:2].tolist()] + vo + [go.tolist()])[1:]] if stop else D.smooth(raw); sl = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]; i0 = len(Pi) - 1 if stop else int(np.argmin(np.hypot(*(P - b[:2]).T))); prev, ok, sg = r[0], True, r[2]
        for s_ in ([] if stop else np.linspace(0.0, v * 1.9, max(2, int(math.ceil(v * 1.9 / 0.04)) + 1))[1:]):              # 閉爪窗內沿路徑走的每一點手臂都要到得了
            p = np.array([np.interp(sl[i0] + s_, sl, P[:, k]) for k in (0, 1)]); bb = np.r_[p, th]; q, e_, sm = CR.DFK.ik_closure_fc(Tg, bb, prev); q = wrap(np.asarray(q, float))
            if e_ > 1e-4 or np.any(q < CR.LIM.lower + 0.05) or np.any(q > CR.LIM.upper - 0.05) or sm < 0.02 or float(np.abs(q - prev).max()) > 0.35 or not CR.base_clear(bb, 0.11) or not CR.clear_ok(bb, q)[0]:
                ok = False; cnt['why_' + ('ik' if (e_ > 1e-4 or sm < 0.02) else 'lim' if (np.any(q < CR.LIM.lower + 0.05) or np.any(q > CR.LIM.upper - 0.05)) else 'jump' if float(np.abs(q - prev).max()) > 0.35 else 'base' if not CR.base_clear(bb, 0.11) else 'clear')] = cnt.get('why_' + ('ik' if (e_ > 1e-4 or sm < 0.02) else 'lim' if (np.any(q < CR.LIM.lower + 0.05) or np.any(q > CR.LIM.upper - 0.05)) else 'jump' if float(np.abs(q - prev).max()) > 0.35 else 'base' if not CR.base_clear(bb, 0.11) else 'clear'), 0) + 1; break
            prev, sg = q, min(sg, float(sm))
        if not ok:
            continue
        cnt['win'] += 1; j = lambda d: P[int(np.clip(np.searchsorted(sl, sl[i0] + d), 0, len(P) - 1))]; t1, t2 = P[i0] - j(-0.25), j(0.25) - P[i0]   # noqa: E731
        turn = abs(wrap(math.atan2(t2[1], t2[0]) - math.atan2(t1[1], t1[0]))) if np.hypot(*t1) > 0.02 and np.hypot(*t2) > 0.02 else 0.0; h_in = math.atan2(t1[1], t1[0])
        reach = float(np.hypot(c[0] - b[0] - CR.ARM_X * math.cos(th), c[1] - b[1] - CR.ARM_X * math.sin(th)))
        T = (float(CR.route_len(F, b)) + float(CR.route_len(Fg, b))) / D.V_NAV + t_slow(v) + 0.5 * turn * (v / 0.1) + 0.6 * abs(wrap(th - h_in)) + 6.0 * max(0.0, reach - 0.42) + 0.05 / sg
        out.append(dict(side='w', sg=0, kh=0.0, v=v, psi=round(psi, 2), rho=round(rho, 3), base=[float(x) for x in b], a=[float(x) for x in a], e=[float(x) for x in (t2 / max(np.hypot(*t2), 1e-6))], flip=bool(fl), cost=round(float(T), 3), q=[float(x) for x in r[0]], sig=float(sg), turn=round(turn, 2), reach=round(reach, 3), raw=raw, **(dict(pth=P, s_stop=float(sl[i0]), flow=dict(v_cap=0.06, r_turn=0.7, r_in=0.08)) if stop else {}), L0=float(CR.route_len(F, b)), L1=float(CR.route_len(Fg, b))))
    out.sort(key=lambda z: z['cost'])
    return out, cnt


def pick(L, k):
    """依估計時間挑 k 個彼此夠不一樣的（位置差 ≥0.18 m、或手的方向差 ≥0.6 rad、或車速不同檔）。每個車速檔至少留一個。"""
    S = []
    dif = lambda x, y: math.hypot(x['base'][0] - y['base'][0], x['base'][1] - y['base'][1]) >= 0.18 or abs(wrap(x['psi'] - y['psi'])) >= 0.6 or (x['v'] != y['v'] and math.hypot(x['base'][0] - y['base'][0], x['base'][1] - y['base'][1]) >= 0.10)   # noqa: E731
    for v in V_SET:
        z = next((x for x in L if x['v'] == v and all(dif(x, s) for s in S)), None)
        if z is not None:
            S.append(z)
    for x in L:
        if len(S) >= k:
            break
        if all(dif(x, s) for s in S):
            S.append(x)
    return sorted(S, key=lambda z: z['cost'])


def run(out, i):
    t0 = time.time(); Y, CR, cx = D.load(i); st = np.r_[np.array(cx['start'], float), 0.0]; meta = {k: cx[k] for k in ('start_n', 'goal_n', 'n_chair', 'tab', 'cyl')}; R = []
    if not CR.base_clear(st, 0.05) or not CR.base_clear(np.r_[np.array(cx['goal'], float), 0.0], 0.05):
        R = [dict(i=i, skip='起點或下一站被家具擋住')]
    else:
        t1 = time.time(); L, cnt = wide(CR, cx, seed=i); t2 = time.time(); R = [dict(i=i, meta=meta, cnt=cnt, n_ok=len(L), t_search=round(t2 - t1, 1))]; print(json.dumps(R[0], ensure_ascii=False), flush=True)
        for j, cd in enumerate(pick(L, K_SIM)):
            w = time.time(); os.environ['PICK_FLOW_V_RUN'] = str(cd['v'])
            try:
                o = D.sim(Y, CR, cx, cd)
            except Exception as x:                                    # noqa: BLE001
                import traceback
                o = dict(end='例外 ' + repr(x)[:120], tb=traceback.format_exc()[-400:])
            R.append(dict(i=i, rank=j, **{k: cd[k] for k in ('v', 'psi', 'rho', 'cost', 'turn', 'reach')}, base=[round(x, 3) for x in cd['base']], sig=round(cd['sig'], 3), L0=round(cd['L0'], 2), L1=round(cd['L1'], 2), start=cx['start_n'], goal=cx['goal_n'], n_chair=cx['n_chair'], wall=round(time.time() - w, 1), **o)); print(json.dumps(R[-1], ensure_ascii=False), flush=True)
    with open(out, 'a') as f:
        for r in R:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')


def report(f, f0):
    ok = lambda r: r.get('end') == 'ok' and r.get('held')            # noqa: E731
    W, M, B = {}, {}, {}
    for x in open(f):
        r = json.loads(x)
        if 'cnt' in r:
            M[r['i']] = r
        elif not r.get('skip'):
            W.setdefault(r['i'], []).append(r)
    for x in open(f0):
        r = json.loads(x)
        if r.get('ped'):
            continue
        if r.get('skip'):
            if '沒有' in r['skip']:
                B[r['i']] = []
        else:
            B.setdefault(r['i'], []).append(r)
    I = sorted(i for i in M if i in B); n0 = n1 = 0; d = []
    print('%-4s %-13s %-3s %-26s %-26s' % ('格局', '起點→下一站', '椅', '現行規則', '放寬後最好的'))
    for i in I:
        b0 = min(B[i], key=lambda r: r['rank']) if B[i] else None; w = min([r for r in W.get(i, []) if ok(r)], key=lambda r: r['T_all'], default=None); a = b0 is not None and ok(b0); n0 += a; n1 += w is not None or a
        if a and w is not None:
            d.append(b0['T_all'] - w['T_all'])
        m = M[i]['meta']; print('%-4d %-13s %-3d %-26s %-26s 可行 %d／%d，搜尋 %.0f s，試 %d 成功 %d' % (i, m['start_n'] + '→' + m['goal_n'], m['n_chair'], '找不到站位' if b0 is None else ('%.1f s' % b0['T_all'] if a else '失敗 ' + str(b0['end'])[:18]), '—' if w is None else '%.1f s 車速 %.2f 伸 %.2f' % (w['T_all'], w['v'], w['reach']), M[i]['n_ok'], M[i]['cnt']['n'], M[i]['t_search'], len(W.get(i, [])), sum(ok(r) for r in W.get(i, []))))
    print('夾得到：現行規則 %d/%d，放寬後 %d/%d' % (n0, len(I), n1, len(I)))
    if d:
        print('兩邊都成功 %d 種：放寬後快 %.2f s（平均；範圍 %.1f～%.1f）' % (len(d), np.mean(d), min(d), max(d)))


if __name__ == '__main__':
    if sys.argv[1] == 'run':
        run(sys.argv[2], int(sys.argv[3]))
    else:
        report(sys.argv[2], sys.argv[3])
