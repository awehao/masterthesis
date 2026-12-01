#!/usr/bin/env python3
"""H1 預測步數曲線：h1_curve.py [--json out.json]
N＝20：W1 M×一般空間（現行完整方法）；N＝1／5／10：results/h1/runs.csv（WB_N）。每格（N, 種子）取首次完整成功。
每個 N 報：
  嘗試／完整成功格／首次嘗試成功率、失敗原因；
  整趟與各段時間（成功格）；
  閉爪誤差（每類抓取第一次閉爪 TCP 位置 mm／姿態 deg，world.log）與重夾次數；
  命令變化：接手期間底盤命令相鄰控制拍差 |Δu|（RMS，ux,uy m/s、uw rad/s）、手臂關節 jerk p95（100 Hz 關節角三階差分，rad/s³）；
  每拍計算時間（d2_d2w.npz log 的 compute_ms，各模式 p50／p95／p99／最大、>50 ms 比例）。
成對比較：與 N＝20 同種子、兩者都成功（Wilcoxon，n≥6）。"""
import collections
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import h1_summary as H1S                                             # noqa: E402
import w1_summary as W1                                              # noqa: E402
import w2_summary as W2S                                             # noqa: E402

NS = [1, 5, 10, 20]
OPS = [o[2] for o in W1.OPS]


def rows_all():
    import csv
    src = [r for r in csv.reader(open(os.path.join(HERE, 'results', 'w1', 'runs.csv'))) if r and r[1] == 'M' and r[2] == 'N']   # 只讀 M×一般空間（避免逐趟分析全部 W1）
    r20 = [dict(W1.load_one(int(r[0]), 'M', 'N', int(r[3])), N=20) for r in src]
    return r20 + H1S.load_h1()


def first_ok(rows):
    ok, att = {}, collections.Counter()
    for r in sorted(rows, key=lambda r: r['run']):
        c = (r['N'], r['seed'])
        att[c] += 1
        if r['verdict'] == 'OK' and c not in ok:
            ok[c] = r
    return ok, att


def motion_stats(run):
    """接手期間（stage≥1）底盤命令相鄰控制拍差 RMS 與手臂關節 jerk p95；compute_ms 依模式。"""
    p = os.path.join(HERE, 'runs', f'm8house_d2_unified_{run}', 'd2_d2w.npz')
    try:
        z = np.load(p, allow_pickle=True)
    except Exception:                                                 # noqa: BLE001
        return None
    c = [str(x) for x in z['cols']]
    R = np.asarray(z['rows'], float)
    m = R[:, c.index('stage')] >= 1
    R = R[m]
    out = {}
    if len(R) > 20:
        u = R[::5, [c.index('ux'), c.index('uy'), c.index('uw')]]        # 100 Hz ⇒ 每 5 列一個控制拍（0.05 s）
        du = np.diff(u, axis=0)
        out['du_rms'] = [float(np.sqrt(np.mean(du[:, i] ** 2))) for i in range(3)]
        q = R[:, [c.index(f'q{i}') for i in range(1, 7)]]
        dt = 0.01
        jerk = np.diff(q, n=3, axis=0) / dt ** 3
        out['arm_jerk_p95'] = float(np.percentile(np.linalg.norm(jerk, axis=1), 95))
    by = collections.defaultdict(list)
    for x in z['log']:
        e = json.loads(str(x))
        if e.get('compute_ms') is not None and e.get('mode'):
            by[e['mode']].append(float(e['compute_ms']))
    out['compute'] = {k: v for k, v in by.items()}
    return out


def pen_x(run):
    """筆位置估計 x（抽屜開好後俯視融合；layout A 抽屜朝 +x，x 越負＝筆越往抽屜深處滑）。"""
    import re
    for nm in ('run.log', 'sup.log'):
        p = os.path.join(HERE, 'runs', f'm8house_d2_unified_{run}', nm)
        if os.path.exists(p):
            m = re.search(r'"what": "dr_marker_estimate", "c_od": \[([-0-9.]+)', open(p, errors='replace').read())
            if m:
                return float(m.group(1))
    return None


def reached(r):
    """走到哪一段：最後一個完成的操作段（W1.OPS 順序）。"""
    last = '未完成任何段'
    for op in OPS:
        if r['ops'].get(op, {}).get('state') == '完成':
            last = op
        else:
            break
    return last


_K = None


def retreat_stats(run):
    """抽屜放手後退開段（PULL 之後第一個 RETREAT）：接觸力峰（log.npz contact_n）、夾爪原始加速度峰（FK，100 Hz 二階差分）、退開時長。"""
    import re
    global _K
    D = os.path.join(HERE, 'runs', f'm8house_d2_unified_{run}')
    try:
        W = open(os.path.join(D, 'world.log'), errors='replace').read()
    except Exception:                                                 # noqa: BLE001
        return None
    ph = [(float(m.group(1)), m.group(2)) for m in re.finditer(r'\{"t": ([0-9.]+), "n": \d+, "what": "pick_phase", "ctrl_t": [0-9.]+, "phase": "([A-Z_]+)"', W)]
    ip = [i for i, (_, p_) in enumerate(ph) if p_ == 'PULL']
    if not ip:
        return None
    ir = [i for i in range(ip[0], len(ph)) if ph[i][1] == 'RETREAT']
    if not ir:
        return None
    ta = ph[ir[0]][0]
    tb = ph[ir[0] + 1][0] if ir[0] + 1 < len(ph) else ta + 4.0
    out = dict(t_s=round(tb - ta, 2))
    try:
        z = np.load(os.path.join(D, 'log.npz'), allow_pickle=True)
        c = [str(x) for x in z['cols']]; L = z['L']
        m = (L[:, c.index('t')] >= ta) & (L[:, c.index('t')] < tb)
        out['contact_n_max'] = float(np.abs(L[m, c.index('contact_n')]).max()) if m.any() else None
    except Exception:                                                 # noqa: BLE001
        pass
    try:
        if _K is None:
            import door_open_exec_ctrl as XO_
            _K = XO_.K
        z = np.load(os.path.join(D, 'd2_d2w.npz'), allow_pickle=True)
        c = [str(x) for x in z['cols']]; R = np.asarray(z['rows'], float)
        m = (R[:, 0] >= ta) & (R[:, 0] < tb)
        Q = R[m][:, [c.index(k) for k in ('x', 'y', 'th', 'q1', 'q2', 'q3', 'q4', 'q5', 'q6')]]
        P = np.array([_K.fk(q, 'link_tcp')[:3, 3] for q in Q])
        out['tcp_acc_max'] = float((np.linalg.norm(np.diff(P, n=2, axis=0), axis=1) / 1e-4).max()) if len(P) > 3 else None
    except Exception:                                                 # noqa: BLE001
        pass
    return out


def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else None


def wil(a, b):
    from scipy.stats import wilcoxon
    d = np.asarray(a, float) - np.asarray(b, float)
    if len(d) < 6 or np.allclose(d, 0):
        return dict(n=len(d), diff_mean=float(d.mean()) if len(d) else None, p=None)
    return dict(n=len(d), diff_mean=float(d.mean()), p=float(wilcoxon(d).pvalue))


def main():
    rows = rows_all()
    ok, att = first_ok(rows)
    S = {}
    for n in NS:
        rs = [r for r in rows if r['N'] == n]
        cells = sorted({r['seed'] for r in rs})
        first = {}
        for r in sorted(rs, key=lambda r: r['run']):
            first.setdefault(r['seed'], r)
        okn = {k: ok[(n, k)] for k in range(1, 11) if (n, k) in ok}
        def _why(r):
            v = str(r['verdict'])
            if 'unknown' in v:                                        # 分析判不出 ⇒ 控制紀錄的受控停止原因（同 W2）
                w, ph = W2S.stop_why(r['run'])
                return f'{w}（{ph}）' if w else v[:60]
            return v[:60]
        fails = collections.Counter(_why(r) for r in rs if r['verdict'] != 'OK')
        ms = {k: motion_stats(r['run']) for k, r in okn.items()}
        comp = collections.defaultdict(list)
        for k, r in okn.items():
            for md, v in ((ms.get(k) or {}).get('compute') or {}).items():
                comp[md] += v
        allc = np.concatenate([np.asarray(v) for v in comp.values()]) if comp else np.array([])
        ce = {k: W2S.close_errs(r['run']) for k, r in okn.items()}
        S[n] = dict(
            attempts=len(rs), cells=len(cells), ok_cells=len(okn),
            first_try_ok=sum(1 for r in first.values() if r['verdict'] == 'OK'), first_try_n=len(first),
            fails=dict(fails.most_common()),
            mission=[okn[k]['mission_s'] for k in sorted(okn)],
            ops={op: [okn[k]['ops'][op]['t'] for k in sorted(okn) if okn[k]['ops'].get(op, {}).get('t') is not None] for op in OPS},
            close={kd: dict(ep=[ce[k][kd]['ep_mm'] for k in ce if kd in ce[k]], er=[ce[k][kd]['er_deg'] for k in ce if kd in ce[k]],
                            regrasp=sum(ce[k][kd]['n_close'] - 1 for k in ce if kd in ce[k])) for kd in W2S.KINDS},
            du_rms=[ms[k]['du_rms'] for k in ms if ms[k] and 'du_rms' in ms[k]],
            arm_jerk=[ms[k]['arm_jerk_p95'] for k in ms if ms[k] and 'arm_jerk_p95' in ms[k]],
            compute_all=dict(n=int(len(allc)), p50=pct(allc, 50), p95=pct(allc, 95), p99=pct(allc, 99),
                             max=float(allc.max()) if len(allc) else None, over50=float((allc > 50).mean()) if len(allc) else None),
            compute_mode={md: dict(n=len(v), p50=pct(v, 50), p95=pct(v, 95), p99=pct(v, 99), max=float(max(v)), over50=float(np.mean(np.asarray(v) > 50)))
                          for md, v in comp.items()},
            seeds_ok=sorted(okn),
            per_run=[dict(run=r['run'], seed=r['seed'], ok=r['verdict'] == 'OK', why=None if r['verdict'] == 'OK' else _why(r), reached=reached(r), pen_x=pen_x(r['run']), retreat=retreat_stats(r['run']))
                     for r in sorted(rs, key=lambda r: r['run'])])
    # 部分段比較（12/01：N＝5／10 主輪全在抽屜放手後失敗）：所有非系統失敗嘗試，各模式每拍計算時間、各類第一次閉爪誤差、退開段接觸力
    PART = {}
    for n in NS:
        rs = [r for r in rows if r['N'] == n and not H1S.is_sys(r)]
        comp = collections.defaultdict(list)
        cl = collections.defaultdict(lambda: dict(ep=[], er=[]))
        for r in rs:
            ms_ = motion_stats(r['run']) or {}
            for md, v in (ms_.get('compute') or {}).items():
                comp[md] += v
            for kd, e in W2S.close_errs(r['run']).items():
                if 'ep_mm' in e:
                    cl[kd]['ep'].append(e['ep_mm']); cl[kd]['er'].append(e['er_deg'])
        PART[n] = dict(runs=[r['run'] for r in rs],
                       compute_mode={md: dict(n=len(v), p50=pct(v, 50), p95=pct(v, 95), p99=pct(v, 99), max=float(max(v)), over50=float(np.mean(np.asarray(v) > 50)))
                                     for md, v in comp.items()},
                       close={kd: dict(n=len(v['ep']), ep=float(np.mean(v['ep'])), er=float(np.mean(v['er']))) for kd, v in cl.items()})
    print('部分段（所有非系統失敗嘗試）：')
    for n in NS:
        q = PART[n]
        print(f"  N={n:2d} 趟 {len(q['runs'])}：" + '｜'.join(f"{md} p50 {v['p50']:.1f} p95 {v['p95']:.1f} max {v['max']:.0f} >50 {100*v['over50']:.1f}%" for md, v in sorted(q['compute_mode'].items()) if v['n'] >= 100))
        print('        閉爪：' + '｜'.join(f"{W2S.KNAME.get(kd, kd)} {v["ep"]:.1f} mm/{v['er']:.2f}°(n={v['n']})" for kd, v in q['close'].items()))
    P = {}
    for n in (1, 5, 10):
        both = [k for k in range(1, 11) if (n, k) in ok and (20, k) in ok]
        P[n] = dict(seeds=both, mission=wil([ok[(n, k)]['mission_s'] for k in both], [ok[(20, k)]['mission_s'] for k in both]))
    out = dict(cells=S, paired_vs_20=P, partial=PART, sys_runs=[r['run'] for r in rows if H1S.is_sys(r)])
    if '--json' in sys.argv:
        json.dump(out, open(sys.argv[sys.argv.index('--json') + 1], 'w'), ensure_ascii=False, indent=1)
    for n in NS:
        s = S[n]
        mi = s['mission']
        print(f"N={n:2d} 嘗試 {s['attempts']:2d} 成功格 {s['ok_cells']:2d}/{s['cells']} 首次成功 {s['first_try_ok']}/{s['first_try_n']}"
              f"  整趟 {np.mean(mi):.1f}±{np.std(mi):.1f} s" if mi else f"N={n:2d} 嘗試 {s['attempts']} 成功格 0/{s['cells']}", end='')
        ca = s['compute_all']
        if ca['n']:
            print(f"  計算 p50 {ca['p50']:.1f} p95 {ca['p95']:.1f} p99 {ca['p99']:.1f} max {ca['max']:.1f} >50ms {100 * ca['over50']:.2f}%", end='')
        if s['du_rms']:
            d = np.mean(np.asarray(s['du_rms']), axis=0)
            print(f"  |Δu|rms {d[0]*1e3:.1f}/{d[1]*1e3:.1f} mm/s {np.degrees(d[2]):.2f}°/s  手臂 jerk p95 {np.mean(s['arm_jerk']):.0f}", end='')
        print()
        if s['fails']:
            print('     失敗：', '；'.join(f'{k} ×{v}' for k, v in s['fails'].items()))
        for kd in ('cyl', 'drawer', 'marker', 'dr_close', 'door_close'):
            c_ = s['close'][kd]
            if c_['ep']:
                print(f"     閉爪 {W2S.KNAME[kd]}：{np.mean(c_['ep']):.1f} mm／{np.mean(c_['er']):.2f}°（n={len(c_['ep'])}，重夾 {c_['regrasp']}）")
    print('逐趟（走到哪一段、筆位置 x）：')
    for n in NS:
        for q in S[n]['per_run']:
            rt = q['retreat'] or {}
            print(f"  N={n:2d} #{q['run']} 種子 {q['seed']:2d} {'成功' if q['ok'] else q['why']}｜完成到：{q['reached']}｜筆 x {q['pen_x']}｜退開 接觸力 {rt.get('contact_n_max')} N 夾爪加速度 {rt.get('tcp_acc_max')}")
    for n, p in P.items():
        print(f"N={n} − N=20 整趟：{p['mission']}")


if __name__ == '__main__':
    main()
