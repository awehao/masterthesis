"""新 ka 行人情境驗證分析（scenario_panel_kaw_1；F／P6 沿用 rl4s2w 同標籤紀錄）。
情境 p1（茶几＋行人 t0 39）、ctw（茶几種子 7＋行人 t0 35.1）、eaw（邊桌 A＋行人 t0 75）；組 F、P6（ka 5）、ka 12.5、ka 20（放盒＋收臂都 ×1.5）。
J 同面板（同情境 F 成功趟為基準；行人最近 <0.30 m 加 0.5；控制拍 >50 ms 每 1% 加 0.2；失敗 3.0，另列只算成功趟）；
另列 時間、底盤／手臂 jerk 比、閉爪誤差、整段與放盒＋收臂段行人最近距離、失敗段。用法：kaw_analysis.py [輸出 json]"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rl4s2_final_analysis as RA  # noqa: E402  （借用 phases）

B = os.path.join(os.path.dirname(os.path.dirname(HERE)), '後續研究', 'B_學習式權重')
PD = os.path.join(B, 'scenario_panel_kaw_1')
SETS = [('F', 'F'), ('P6', 'ka 5（P6）'), ('wka12p5_v15', 'ka 12.5'), ('wka20p0_v15', 'ka 20')]
SC = [('p1', '茶几＋行人 t0 39'), ('ctw', '茶几種子 7＋行人'), ('eaw', '邊桌 A＋行人 t0 75')]


def main():
    rows = [json.loads(l) for l in open(os.path.join(PD, 'runs.jsonl'))]
    res = dict(scen={}, pooled={})
    for s, sz in SC:
        fs = [r['res'] for r in rows if r['s'] == s and r['k'] == 'F' and r['res'].get('ok')]
        if not fs:
            continue
        ref = dict(T=np.mean([x['T_seg'] for x in fs]), jb=np.mean([x['jerk_base_rms'] for x in fs]), ja=np.mean([x['jerk_arm_rms'] for x in fs]),
                   e=np.mean([x.get('close_ep_mm') or 1.0 for x in fs]))
        S = {}
        for k, kz in SETS:
            xs = [r for r in rows if r['s'] == s and r['k'] == k]
            if not xs:
                continue
            Js, Jok, T, jbs, jas, eps, wd, wbs, bsd, fail = [], [], [], [], [], [], [], [], [], []
            for r in xs:
                x = r['res']
                ph = RA.phases(x.get('tag') or r['tag'])
                if x.get('ok'):
                    jb, ja = x['jerk_base_rms'] / ref['jb'], x['jerk_arm_rms'] / ref['ja']
                    ep = x.get('close_ep_mm') or ref['e']
                    j = x['T_seg'] / ref['T'] + 0.3 * 0.5 * (jb + ja) + 0.2 * ep / ref['e']
                    if x.get('walker_dmin') is not None and x['walker_dmin'] < 0.30:
                        j += 0.5
                    tk = x.get('ticks') or {}
                    if tk.get('n'):
                        j += 0.2 * 100.0 * tk['over50'] / tk['n']
                    Jok.append(j); T.append(x['T_seg']); jbs.append(jb); jas.append(ja); eps.append(ep)
                    if ph.get('bin', {}).get('dur') is not None and ph.get('stow', {}).get('dur') is not None:
                        bsd.append(ph['bin']['dur'] + ph['stow']['dur'])
                    Js.append(j)
                else:
                    Js.append(3.0)
                    fail.append(ph.get('_last'))
                if x.get('walker_dmin') is not None:
                    wd.append(x['walker_dmin'])
                dd = [ph[q]['dmin'] for q in ('bin', 'stow') if ph.get(q, {}).get('dmin') is not None]
                if dd:
                    wbs.append(min(dd))
            m = lambda a, d=4: None if not a else round(float(np.mean(a)), d)   # noqa: E731
            S[k] = dict(name=kz, n=len(xs), n_ok=len(Jok), J=m(Js), J_ok=m(Jok), Jok=[round(j, 4) for j in Jok], T=m(T, 2), Ts=[round(t, 2) for t in T],
                        jb=m(jbs, 3), ja=m(jas, 3), ep_mm=m(eps, 2), walker_dmin=None if not wd else round(float(min(wd)), 3),
                        walker_dmin_binstow=None if not wbs else round(float(min(wbs)), 3), binstow_s=m(bsd, 2), fail_at=fail)
        res['scen'][s] = dict(name=sz, ref_T=round(float(ref['T']), 2), sets=S)
    for k, kz in SETS:
        cs = [res['scen'][s]['sets'].get(k) for s in res['scen']]
        if cs and all(c and c['J_ok'] is not None for c in cs):
            res['pooled'][k] = dict(name=kz, J_ok=round(float(np.mean([c['J_ok'] for c in cs])), 4), ja=round(float(np.mean([c['ja'] for c in cs])), 3),
                                    jb=round(float(np.mean([c['jb'] for c in cs])), 3), n_ok=sum(c['n_ok'] for c in cs), n=sum(c['n'] for c in cs))
    for s, Sx in res['scen'].items():
        print(f"== {Sx['name']}（F 成功趟平均 {Sx['ref_T']} s）")
        for k, c in Sx['sets'].items():
            print(f"  {c['name']:<10} 成功 {c['n_ok']}/{c['n']} | J {c['J']}（成功 {c['J_ok']}）| T {c['Ts']} | jb {c['jb']} ja {c['ja']} | e {c['ep_mm']} mm"
                  f" | 行人最近 {c['walker_dmin']}（放盒收臂 {c['walker_dmin_binstow']}）| 放盒＋收臂 {c['binstow_s']} s" + (f" | 失敗在 {c['fail_at']}" if c['fail_at'] else ''))
    print('== 三情境平均（成功趟）')
    for k, p in res['pooled'].items():
        print(f"  {p['name']:<10} J {p['J_ok']} | jb {p['jb']} ja {p['ja']} | 成功 {p['n_ok']}/{p['n']}")
    if len(sys.argv) > 1:
        json.dump(res, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
