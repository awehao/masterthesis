"""ka 再搜尋分析（scenario_panel_karm_1；放盒＋收臂固定 ×1.5，其餘權重同 F，ka＝5／7.5／10／12.5／15／20）。
看：整段 J（同位置 F 成功趟為基準，同面板式含即時性扣分）、時間比、底盤／手臂 jerk 比、閉爪誤差（抓取精度，mm）、成功率；
另列抓取段（接管→抬起）與放盒＋收臂段的手臂 jerk。三位置平均＋逐趟雜訊。用法：karm_analysis.py [輸出 json]"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import wspeed_analysis as WA  # noqa: E402  （借用 phase_jerk）

B = os.path.join(os.path.dirname(os.path.dirname(HERE)), '後續研究', 'B_學習式權重')
PD = os.path.join(B, 'scenario_panel_karm_1')
KA = [(5.0, 'P6'), (7.5, 'wka7p5_v15'), (10.0, 'waU_v15'), (12.5, 'wka12p5_v15'), (15.0, 'wka15p0_v15'), (20.0, 'wka20p0_v15')]
LOCS = ['ct', 'ea', 'eb']

rows = [json.loads(l) for l in open(os.path.join(PD, 'runs.jsonl'))]
for r in rows:                                                        # 沿用的重試趟（標籤加 r）在 12/19 修正前會評分失敗（找原標籤的檔）⇒ 這裡用重試趟檔重新評分
    if any(str(w).startswith('score_error') for w in (r['res'].get('why') or [])) and os.path.exists(os.path.join(WA.SS.D, r['tag'] + 'r_stub.json')):
        r['res'] = WA.SS.score(r['tag'] + 'r')
        r['tag'] = r['tag'] + 'r'
        r['rescored'] = True
res = dict(locs={}, pooled={})
for s in LOCS:
    fs = [r['res'] for r in rows if r['s'] == s and r['k'] == 'F' and r['res'].get('ok')]
    if not fs:
        continue
    ref = dict(T=np.mean([x['T_seg'] for x in fs]), jb=np.mean([x['jerk_base_rms'] for x in fs]), ja=np.mean([x['jerk_arm_rms'] for x in fs]),
               e=np.mean([x.get('close_ep_mm') or 1.0 for x in fs]))
    L = {}
    for ka, k in KA:
        xs = [r for r in rows if r['s'] == s and r['k'] == k]
        if not xs:
            continue
        ok = [r for r in xs if r['res'].get('ok')]
        Js, ts, jbs, jas, eps, pre_a, bs_a = [], [], [], [], [], [], []
        for r in ok:
            x = r['res']
            t, jb, ja = x['T_seg'] / ref['T'], x['jerk_base_rms'] / ref['jb'], x['jerk_arm_rms'] / ref['ja']
            ep = x.get('close_ep_mm') or ref['e']
            j = t + 0.3 * 0.5 * (jb + ja) + 0.2 * ep / ref['e']
            tk = x.get('ticks') or {}
            if tk.get('n'):
                j += 0.2 * 100.0 * tk['over50'] / tk['n']
            Js.append(j); ts.append(t); jbs.append(jb); jas.append(ja); eps.append(ep)
            p = WA.phase_jerk(r['tag'])
            if p:
                pre_a.append(p['pre']['ja']); bs_a.append(p['bs']['ja'])
        m = lambda a, d=4: None if not a else round(float(np.mean(a)), d)   # noqa: E731
        L[k] = dict(ka=ka, n=len(xs), n_ok=len(ok), why=[r['res'].get('why') for r in xs if not r['res'].get('ok')],
                    J=m(Js), J_sd=None if len(Js) < 2 else round(float(np.std(Js, ddof=1)), 4), Js=[round(j, 4) for j in Js],
                    t=m(ts), jb=m(jbs, 3), ja=m(jas, 3), ep_mm=m(eps, 2), ep_max=None if not eps else round(float(max(eps)), 2),
                    pre_ja=m(pre_a, 3), bs_ja=m(bs_a, 3))
    res['locs'][s] = dict(ref_T=round(float(ref['T']), 2), ref_ep_mm=round(float(ref['e']), 2), cells=L)
for ka, k in KA:
    cs = [res['locs'][s]['cells'].get(k) for s in res['locs']]
    if cs and all(c and c['J'] is not None for c in cs):
        res['pooled'][k] = dict(ka=ka, J=round(float(np.mean([c['J'] for c in cs])), 4), t=round(float(np.mean([c['t'] for c in cs])), 4),
                                jb=round(float(np.mean([c['jb'] for c in cs])), 3), ja=round(float(np.mean([c['ja'] for c in cs])), 3),
                                ep_mm=round(float(np.mean([c['ep_mm'] for c in cs])), 2), n_ok=sum(c['n_ok'] for c in cs), n=sum(c['n'] for c in cs))
sds = [c['J_sd'] for s in res['locs'] for c in res['locs'][s]['cells'].values() if c['J_sd'] is not None]
res['noise_sd_per_run'] = None if not sds else round(float(np.mean(sds)), 4)

print('\n========== ka 再搜尋（放盒＋收臂 ×1.5）==========')
for s, Ls in res['locs'].items():
    print(f"== {s}（F 整段 {Ls['ref_T']} s、F 閉爪誤差 {Ls['ref_ep_mm']} mm）  J±sd [成功/趟]｜時間比｜底盤 jerk 比｜手臂 jerk 比｜閉爪誤差 mm（最大）｜抓取段／放盒收臂段手臂 jerk")
    for ka, k in KA:
        c = Ls['cells'].get(k)
        if not c:
            continue
        sd = '' if c['J_sd'] is None else '±%.3f' % c['J_sd']
        print(f"  ka {ka:<5} J {c['J']}{sd} [{c['n_ok']}/{c['n']}] | t {c['t']} | jb {c['jb']} | ja {c['ja']} | e {c['ep_mm']}（{c['ep_max']}）| {c['pre_ja']} / {c['bs_ja']}"
              + ('' if not c['why'] else f"  失敗 {c['why']}"))
print('== 三位置平均')
for ka, k in KA:
    p = res['pooled'].get(k)
    if p:
        print(f"  ka {ka:<5} J {p['J']} | t {p['t']} | jb {p['jb']} | ja {p['ja']} | e {p['ep_mm']} mm | 成功 {p['n_ok']}/{p['n']}")
print('逐趟 J 標準差（平均）', res['noise_sd_per_run'])
if len(sys.argv) > 1:
    json.dump(res, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)
