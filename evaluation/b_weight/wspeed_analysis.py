"""速度 × 權重分析（scenario_panel_wspeed_1）。
問題：加速後，能不能靠改 W-GMPC 權重把增加的抖動壓下來、同時保住省下的時間？若最佳權重隨速度改變（交互作用），才有理由讓 RL 聯合調速度與權重。
輸出：
  (1) 各位置 × 權重 × 速度：成功數、整段 J（同位置 F 成功趟平均為基準，同面板式）、時間比、平順比；
  (2) 放盒＋收臂段（pick_lifted→pick_stowed）自己的底盤／手臂 jerk RMS（同 seg_score 算法、只取該段），以及之前（接管→抬起）的 jerk；
  (3) 交互作用：ΔJ(w, v) = J(w, v) − J(F, v)，看權重效果是否隨速度變；每個速度的最佳權重。
用法：wspeed_analysis.py [輸出 json]"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import seg_score as SS  # noqa: E402

B = os.path.join(os.path.dirname(os.path.dirname(HERE)), '後續研究', 'B_學習式權重')
PANEL_DIR = os.path.join(B, 'scenario_panel_wspeed_1')
WS = ['F', 'Sm', 'qU', 'aU']
VS = ['10', '125', '15', '175']
VX = {'10': 1.0, '125': 1.25, '15': 1.5, '175': 1.75}
WZH = dict(F='F', Sm='偏重平順（kb×2、ka×1.5）', qU='偏重追蹤（kq×2.5）', aU='偏重手臂平順（ka×2）')
LOCS = ['ct', 'ea']


def key(w, v):
    return {('F', '10'): 'F', ('F', '15'): 'P6'}.get((w, v), 'w%s_v%s' % (w, v))


def phase_jerk(tag):
    """放盒＋收臂段、以及之前（接管→抬起）的底盤／手臂 jerk RMS；算法同 seg_score.score。"""
    try:
        w = json.load(open(os.path.join(SS.D, tag + '_d2w.json')))
        rows = np.load(os.path.join(SS.D, tag + '_stub.npz'))['rows']
    except Exception:                                                 # noqa: BLE001
        return {}
    ev = {}
    for e in w['events']:
        ev.setdefault(e['what'], e)
    t0 = ev.get('d2_takeover', {}).get('t')
    tl, ts = ev.get('pick_lifted', {}).get('t'), ev.get('pick_stowed', {}).get('t')
    if t0 is None or tl is None or ts is None:
        return {}
    t1 = float(ev['seg_end']['t']) if 'seg_end' in ev else float(rows[-1, 0])
    R = rows[(rows[:, 0] >= t0) & (rows[:, 0] <= t1)]
    dt = 0.01
    th, tw = R[:, 3], R[:, 11:14]
    V = np.c_[np.cos(th) * tw[:, 0] - np.sin(th) * tw[:, 1], np.sin(th) * tw[:, 0] + np.cos(th) * tw[:, 1]]
    Vs = SS._ma(V, SS.SMOOTH_K)
    qd = SS._ma(np.diff(R[:, 4:10], axis=0) / dt, SS.SMOOTH_K)
    jb = np.linalg.norm(np.diff(Vs, n=2, axis=0) / dt ** 2, axis=1) ** 2          # 對齊 R[1:-1]
    ja = ((np.diff(qd, n=2, axis=0) / dt ** 2) ** 2).sum(1)                       # 對齊約 R[1:-2]
    tb_, ta_ = R[1:1 + len(jb), 0], R[1:1 + len(ja), 0]
    out = {}
    for nm, a, b in (('pre', t0, tl), ('bs', tl, ts)):
        mb, ma = (tb_ >= a) & (tb_ < b), (ta_ >= a) & (ta_ < b)
        out[nm] = dict(dur=round(float(b - a), 2), jb=round(float(np.sqrt(jb[mb].mean())), 3) if mb.any() else None,
                       ja=round(float(np.sqrt(ja[ma].mean())), 3) if ma.any() else None)
    return out



def main():
    rows = [json.loads(l) for l in open(os.path.join(PANEL_DIR, 'runs.jsonl'))]
    res = dict(locs={}, pooled={})
    for s in LOCS:
        fs = [r['res'] for r in rows if r['s'] == s and r['k'] == 'F' and r['res'].get('ok')]
        if not fs:
            continue
        ref = dict(T=np.mean([x['T_seg'] for x in fs]), jb=np.mean([x['jerk_base_rms'] for x in fs]), ja=np.mean([x['jerk_arm_rms'] for x in fs]),
                   e=np.mean([x.get('close_ep_mm') or 1.0 for x in fs]))
        fph = [phase_jerk(r['tag']) for r in rows if r['s'] == s and r['k'] == 'F' and r['res'].get('ok')]
        fph = [p for p in fph if p]
        ref_bs = dict(jb=np.mean([p['bs']['jb'] for p in fph]), ja=np.mean([p['bs']['ja'] for p in fph]), dur=np.mean([p['bs']['dur'] for p in fph]))
        L = {}
        for w in WS:
            for v in VS:
                xs = [r for r in rows if r['s'] == s and r['k'] == key(w, v)]
                ok = [r for r in xs if r['res'].get('ok')]
                if not xs:
                    continue
                Js, ts, sms, bsd, bsb, bsa = [], [], [], [], [], []
                for r in ok:
                    x = r['res']
                    t = x['T_seg'] / ref['T']
                    sm = 0.5 * (x['jerk_base_rms'] / ref['jb'] + x['jerk_arm_rms'] / ref['ja'])
                    j = t + 0.3 * sm + 0.2 * (x.get('close_ep_mm') or ref['e']) / ref['e']
                    tk = x.get('ticks') or {}
                    if tk.get('n'):                                       # 同面板評分：控制拍 >50 ms 每 1% 加 0.2（無行人，淨空項不適用）
                        j += 0.2 * 100.0 * tk['over50'] / tk['n']
                    Js.append(j)
                    ts.append(t)
                    sms.append(sm)
                    p = phase_jerk(r['tag'])
                    if p:
                        bsd.append(p['bs']['dur'])
                        bsb.append(p['bs']['jb'] / ref_bs['jb'])
                        bsa.append(p['bs']['ja'] / ref_bs['ja'])
                m = lambda a, d=4: None if not a else round(float(np.mean(a)), d)   # noqa: E731
                L[key(w, v)] = dict(w=w, v=v, n=len(xs), n_ok=len(ok), J=m(Js), J_sd=None if len(Js) < 2 else round(float(np.std(Js, ddof=1)), 4), Js=[round(j, 4) for j in Js],
                                    t=m(ts), sm=m(sms), bs_dur=m(bsd, 2), bs_jb=m(bsb, 3), bs_ja=m(bsa, 3))
        res['locs'][s] = dict(ref_T=round(float(ref['T']), 2), ref_bs_dur=round(float(ref_bs['dur']), 2), cells=L)

    # 兩位置平均（兩位置都有成功趟才算）＋交互作用
    for w in WS:
        for v in VS:
            k = key(w, v)
            cs = [res['locs'][s]['cells'].get(k) for s in res['locs']]
            if all(c and c['J'] is not None for c in cs) and cs:
                res['pooled'][k] = dict(w=w, v=v, J=round(float(np.mean([c['J'] for c in cs])), 4), t=round(float(np.mean([c['t'] for c in cs])), 4),
                                        sm=round(float(np.mean([c['sm'] for c in cs])), 4),
                                        bs_jb=None if any(c['bs_jb'] is None for c in cs) else round(float(np.mean([c['bs_jb'] for c in cs])), 3),
                                        bs_ja=None if any(c['bs_ja'] is None for c in cs) else round(float(np.mean([c['bs_ja'] for c in cs])), 3),
                                        n_ok=sum(c['n_ok'] for c in cs), n=sum(c['n'] for c in cs))
    P = res['pooled']
    res['delta_vs_F'] = {w: {v: (None if key(w, v) not in P or key('F', v) not in P else round(P[key(w, v)]['J'] - P[key('F', v)]['J'], 4)) for v in VS} for w in WS if w != 'F'}
    res['best_per_speed'] = {v: min((w for w in WS if key(w, v) in P), key=lambda w: P[key(w, v)]['J'], default=None) for v in VS}
    # 雜訊：每格逐趟 J 的標準差（兩位置所有格平均）
    sds = [c['J_sd'] for s in res['locs'] for c in res['locs'][s]['cells'].values() if c['J_sd'] is not None]
    res['noise_sd_per_run'] = None if not sds else round(float(np.mean(sds)), 4)

    for s, Ls in res['locs'].items():
        print(f"== {s}（F 整段 {Ls['ref_T']} s；F 放盒＋收臂 {Ls['ref_bs_dur']} s）  J±sd [成功/趟]｜時間比｜平順比｜放盒收臂段 秒／底盤 jerk 比／手臂 jerk 比")
        for w in WS:
            for v in VS:
                c = Ls['cells'].get(key(w, v))
                if not c:
                    continue
                sd = '' if c['J_sd'] is None else '±%.3f' % c['J_sd']
                print(f"  {w:<3} ×{VX[v]:<5} J {c['J']}{sd} [{c['n_ok']}/{c['n']}] | t {c['t']} | sm {c['sm']} | 段 {c['bs_dur']} s / {c['bs_jb']} / {c['bs_ja']}")
    print('== 兩位置平均 J（越低越好）')
    print('權重      ' + ''.join('×%-8s' % VX[v] for v in VS))
    for w in WS:
        print('%-9s ' % w + ''.join('%-9s' % ('—' if key(w, v) not in P else '%.3f' % P[key(w, v)]['J']) for v in VS))
    print('ΔJ（相對同速度 F，負＝較好）：', json.dumps(res['delta_vs_F'], ensure_ascii=False))
    print('各速度最佳權重：', res['best_per_speed'], '｜逐趟 J 標準差（平均）', res['noise_sd_per_run'])
    if len(sys.argv) > 1:
        json.dump(res, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
