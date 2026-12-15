"""12/15 後續研究 B：情境自適應的天花板檢查（決定要不要訓練 RL）。

問題：「最好的權重會不會隨情境改變？」若各情境事後挑最佳權重（oracle）比單一最佳固定權重 F 好得不明顯（< 重複趟波動），
RL（看情境換權重）就沒有空間。
做法：8 個情境 × 9 組權重（原權重 O、最佳固定 F、F 單軸往上／往下 7 組），O／F 各 2 趟、其餘 1 趟；
倍率語意同 search_fixed_1（舊包裝：取物段＝名目²），才能跟 F 的搜尋結果直接比。
J 同搜尋（時間比＋0.3 平順比＋0.2 閉爪誤差比＋安全／即時罰；失敗＝3），基準＝該情境 O 成功趟平均。
用法：python3 scenario_panel.py <輸出資料夾> [--dry] [--analyze]
可中斷後同指令接續（已有結果的趟直接讀）。"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import search_fixed as SF                                             # noqa: E402

F = dict(kq=0.3934, kb=1.6847, ka=5.0, kw=3.1434)                     # search_fixed_1 最佳 J（新情境驗證 J 1.321）
LO, HI = 0.2, 5.0


def _f(**k):
    m = dict(F)
    for kk, fac in k.items():
        m[kk] = round(min(HI, max(LO, F[kk] * fac)), 4)
    return m


PANEL = dict(O=dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0), F=dict(F),
             qU=_f(kq=2.5), qD=_f(kq=0.5), bU=_f(kb=2.0), bD=_f(kb=0.5), wU=_f(kw=1.6), wD=_f(kw=0.5), aD=_f(ka=0.5))
# 行人時間偏移：用 vfx_b_* 軌跡離線掃 D2_WALKER_T0（行人速度比例 0.75）挑出「夾取時擦身 0.25–0.27 m」「接近途中路線交叉」
SCEN = dict(
    q=dict(zh='安靜（無行人）', env=dict(CYL_SEED=5, D2_WALKERS=0)),
    p1=dict(zh='夾取時行人擦身 A', env=dict(CYL_SEED=5, D2_WALKER_T0=39)),
    p2=dict(zh='夾取時行人擦身 B', env=dict(CYL_SEED=2, D2_WALKER_T0=39)),
    d1=dict(zh='接近途中行人橫越 A', env=dict(CYL_SEED=5, D2_WALKER_T0=88)),
    d2=dict(zh='接近途中行人橫越 B', env=dict(CYL_SEED=2, D2_WALKER_T0=87)),
    f=dict(zh='行人快一倍', env=dict(CYL_SEED=4, D2_WALKER_T0=50, D2_WALKER_SPEED_SCALE=1.5)),
    e=dict(zh='圓柱在桌子東側', env=dict(CYL_SEED=5, CYL_SIDE='east', D2_WALKER_T0=66)),
    c=dict(zh='圓柱在桌面中間', env=dict(CYL_SEED=6, CYL_XY='1.369,2.143', D2_WALKER_T0=62)),
)
CF = dict(lam_s=0.3, lam_e=0.2, fail=3.0, d_safe=0.30, pen_safe=0.5, pen_rt=0.2)


def plan():
    """先 O、F 第 1 趟（各情境都有基準就能先看）→ 單軸 7 組 → O、F 第 2 趟。"""
    P = []
    for s in SCEN:
        for k in ('O', 'F'):
            P.append((s, k, 1))
    for k in PANEL:
        if k in ('O', 'F'):
            continue
        for s in SCEN:
            P.append((s, k, 1))
    for s in SCEN:
        for k in ('O', 'F'):
            P.append((s, k, 2))
    return P


def tag_of(s, k, r):
    return 'sp1_%s_%s_r%d' % (s, k, r)


def env_of(s, k):
    e = {kk: str(v) for kk, v in SCEN[s]['env'].items()}
    e.update(SF.env_of(PANEL[k]))
    return e


def analyze(out):
    rows = [json.loads(l) for l in open(os.path.join(out, 'runs.jsonl'))] if os.path.exists(os.path.join(out, 'runs.jsonl')) else []
    by = {}
    for r in rows:
        by.setdefault((r['s'], r['k']), []).append(r['res'])
    res = dict(scen={}, panel=PANEL)
    allJ = {k: [] for k in PANEL}
    for s in SCEN:
        oks = [x for x in by.get((s, 'O'), []) if x.get('ok') and x.get('T_seg') is not None]
        if not oks:
            res['scen'][s] = dict(zh=SCEN[s]['zh'], note='O 沒有成功趟，無基準'); continue
        ref = dict(T_seg=np.mean([x['T_seg'] for x in oks]), jerk_base_rms=np.mean([x['jerk_base_rms'] for x in oks]),
                   jerk_arm_rms=np.mean([x['jerk_arm_rms'] for x in oks]), close_ep_mm=np.mean([x['close_ep_mm'] for x in oks if x.get('close_ep_mm')] or [1.0]))
        S = dict(zh=SCEN[s]['zh'], ref=dict((a, round(float(b), 4)) for a, b in ref.items()), sets={})
        for k in PANEL:
            xs = by.get((s, k), [])
            if not xs:
                continue
            Js, parts = [], []
            for x in xs:
                J, p = SF.cost([x], [ref], CF)
                Js.append(J); parts.append(p[0])
            S['sets'][k] = dict(J=round(float(np.mean(Js)), 4), Js=[round(j, 4) for j in Js], n=len(Js), n_fail=sum(1 for p in parts if p.get('fail')),
                                t=[p.get('t') for p in parts], s=[p.get('s') for p in parts], e=[p.get('e') for p in parts],
                                dmin=[x.get('walker_dmin') for x in xs], T=[x.get('T_seg') for x in xs], why=[x.get('why') for x in xs if not x.get('ok')])
            allJ[k].append((s, float(np.mean(Js))))
        if 'F' in S['sets']:
            best = min(S['sets'], key=lambda k: S['sets'][k]['J'])
            S['best'] = best
            S['gain_vs_F'] = round(S['sets']['F']['J'] - S['sets'][best]['J'], 4)
            fj = S['sets']['F']['Js']
            S['F_rep_diff'] = round(abs(fj[0] - fj[1]), 4) if len(fj) == 2 else None
        res['scen'][s] = S
    done = [s for s in res['scen'] if 'gain_vs_F' in res['scen'][s] and len(res['scen'][s]['sets']) == len(PANEL)]
    if done:
        oracle = float(np.mean([res['scen'][s]['sets'][res['scen'][s]['best']]['J'] for s in done]))
        glob = {k: float(np.mean([res['scen'][s]['sets'][k]['J'] for s in done])) for k in PANEL}
        gbest = min(glob, key=glob.get)
        F_rep = [res['scen'][s]['F_rep_diff'] for s in done if res['scen'][s].get('F_rep_diff') is not None]
        res['summary'] = dict(n_scen=len(done), oracle_mean=round(oracle, 4), fixed_mean={k: round(v, 4) for k, v in glob.items()},
                              best_single=gbest, ceiling_vs_F=round(glob['F'] - oracle, 4), ceiling_vs_best_single=round(glob[gbest] - oracle, 4),
                              F_rep_absdiff_mean=round(float(np.mean(F_rep)), 4) if F_rep else None,
                              F_rep_sd_est=round(float(np.mean(F_rep)) / math.sqrt(2) * math.sqrt(math.pi / 2), 4) if F_rep else None,
                              best_per_scen={s: res['scen'][s]['best'] for s in done})
    json.dump(res, open(os.path.join(out, 'summary.json'), 'w'), ensure_ascii=False, indent=1)
    return res


def main():
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    if '--analyze' in sys.argv:
        r = analyze(out)
        print(json.dumps(r.get('summary'), ensure_ascii=False, indent=1))
        for s, S in r['scen'].items():
            print(s, S.get('zh'), 'best', S.get('best'), 'gain', S.get('gain_vs_F'), {k: v['J'] for k, v in S.get('sets', {}).items()})
        return
    json.dump(dict(panel=PANEL, scen=SCEN, cf=CF, plan=[tag_of(*p) for p in plan()]), open(os.path.join(out, 'config.json'), 'w'), ensure_ascii=False, indent=1)
    P = plan()
    if '--dry' in sys.argv:
        for s, k, r in P:
            print(tag_of(s, k, r), env_of(s, k))
        print(len(P), 'runs')
        return
    done = set()
    if os.path.exists(os.path.join(out, 'runs.jsonl')):
        done = {json.loads(l)['tag'] for l in open(os.path.join(out, 'runs.jsonl'))}
    for i, (s, k, r) in enumerate(P):
        tag = tag_of(s, k, r)
        if tag in done:
            continue
        t_ = time.time()
        res = SF.run_seg(tag, env_of(s, k))
        rec = dict(tag=tag, s=s, k=k, r=r, env=env_of(s, k), res=res, wall_s=round(time.time() - t_, 1))
        with open(os.path.join(out, 'runs.jsonl'), 'a') as f:
            f.write(json.dumps(rec, ensure_ascii=False, default=str) + '\n')
        print('%d/%d %s ok=%s T=%s dmin=%s why=%s (%.0f s)' % (i + 1, len(P), tag, res.get('ok'), res.get('T_seg'), res.get('walker_dmin'), res.get('why'), time.time() - t_), flush=True)
        if (i + 1) % 8 == 0:
            analyze(out)
    r = analyze(out)
    print('summary', json.dumps(r.get('summary'), ensure_ascii=False))


if __name__ == '__main__':
    main()
