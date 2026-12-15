"""後續研究 B：固定權重搜尋結束後（12/15）。
1. 新情境重複驗證：原權重（o）、搜尋中最佳 J 候選（b）、CMA-ES 最終均值（m），3 個新情境 × 2 趟，交錯跑。
2. 以「同情境原權重兩趟平均」為基準算同一個目標函數 J，選 b／m 較好者（都不比 o 好就用原權重）。
3. 寫段落策略搜尋設定（drive／reach／carry，10 維，起點＝選到的固定權重），並在背景啟動搜尋。
用法：after_fixed.py [--no-launch]"""
import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import seg_score                                                      # noqa: E402
from search_fixed import DEFAULT, KEYS, cost                          # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
BW = os.path.join(ROOT, '後續研究', 'B_學習式權重')
SF = os.path.join(BW, 'search_fixed_1')
OUT = os.path.join(BW, 'validate_fixed_1')
POL = os.path.join(BW, 'search_policy_1')
D = os.path.join(ROOT, 'evaluation', 'results', 'motm_direct', 'd2')
CTX = [dict(CYL_SEED=4, D2_WALKER_T0=50), dict(CYL_SEED=5, D2_WALKER_T0=66), dict(CYL_SEED=2, D2_WALKER_T0=62)]   # 搜尋沒用過的情境
REP = 2
fmt = lambda d: ','.join(str(d[k]) for k in KEYS)                     # noqa: E731


def tag_done(t):
    return t if os.path.exists(os.path.join(D, t + '_stub.json')) else (t + 'r' if os.path.exists(os.path.join(D, t + 'r_stub.json')) else t)


def main():
    os.makedirs(OUT, exist_ok=True)
    ev = [json.loads(l_) for l_ in open(os.path.join(SF, 'evals.jsonl')) if l_.strip()]
    ok = [e for e in ev if all(e['ok'])]
    best = min(ok, key=lambda e: e['J'])
    st = json.load(open(os.path.join(SF, 'state.json')))
    cand = dict(o=dict(kq=1.0, kb=1.0, ka=1.0, kw=1.0), b=dict(best['mult']), m={k: round(float(math.exp(v)), 4) for k, v in zip(KEYS, st['m'])})
    json.dump(dict(cand=cand, best_eval=best, n_evals=len(ev), ctx=CTX), open(os.path.join(OUT, 'cand.json'), 'w'), ensure_ascii=False, indent=1)
    lines = ['# 固定權重新情境驗證（after_fixed.py 自動產生）']
    for r in range(1, REP + 1):
        for c, cx in enumerate(CTX):
            for k in 'obm':
                lines.append('vfx_%s_c%d_r%d CYL_SEED=%d D2_WALKER_T0=%d B_W=%s' % (k, c, r, cx['CYL_SEED'], cx['D2_WALKER_T0'], fmt(cand[k])))
    lp = os.path.join(OUT, 'list.txt')
    open(lp, 'w').write('\n'.join(lines) + '\n')
    subprocess.run(['bash', os.path.join(HERE, 'seg_batch.sh'), lp])
    R = {k: [[None] * REP for _ in CTX] for k in 'obm'}
    for k in 'obm':
        for c in range(len(CTX)):
            for r in range(REP):
                t = tag_done('vfx_%s_c%d_r%d' % (k, c, r + 1))
                try:
                    R[k][c][r] = seg_score.score(t)
                except Exception as e:                                # noqa: BLE001
                    R[k][c][r] = dict(tag=t, ok=False, why=['score_error:' + repr(e)[:120]])
    cf = dict(DEFAULT, **json.load(open(os.path.join(SF, 'config.json'))))
    refs = []
    for c in range(len(CTX)):
        oo = [x for x in R['o'][c] if x.get('ok') and x.get('T_seg') is not None]
        refs.append(None if not oo else {f: float(np.mean([float(x.get(f) or 0.0) for x in oo])) for f in ('T_seg', 'jerk_base_rms', 'jerk_arm_rms', 'close_ep_mm')})
    summ = {}
    for k in 'obm':
        Js, rows = [], []
        for c in range(len(CTX)):
            if refs[c] is None:
                continue
            for r in range(REP):
                J, parts = cost([R[k][c][r]], [refs[c]], cf)
                Js.append(J); rows.append(dict(c=c, r=r + 1, tag=R[k][c][r].get('tag'), ok=R[k][c][r].get('ok'), T=R[k][c][r].get('T_seg'), J=round(J, 4), parts=parts))
        summ[k] = dict(mult=cand[k], J_mean=round(float(np.mean(Js)), 4) if Js else None, J_sd=round(float(np.std(Js)), 4) if Js else None, n_fail=sum(1 for x in rows if not x['ok']), rows=rows)
    pick = min(('b', 'm'), key=lambda k: summ[k]['J_mean'] if summ[k]['J_mean'] is not None else 9e9)
    if summ['o']['J_mean'] is not None and (summ[pick]['J_mean'] is None or summ[pick]['J_mean'] >= summ['o']['J_mean']):
        pick = 'o'
    summ['pick'] = pick
    json.dump(summ, open(os.path.join(OUT, 'summary.json'), 'w'), ensure_ascii=False, indent=1)
    md = ['# 固定權重新情境驗證（%d 情境 × %d 趟）' % (len(CTX), REP), '', '| 組 | 倍率 kq,kb,ka,kw | J 平均 | J 標準差 | 失敗 | T_seg |', '|---|---|---|---|---|---|']
    for k, nm in (('o', '原權重'), ('b', '搜尋最佳 J'), ('m', 'CMA-ES 均值')):
        md.append('| %s | %s | %s | %s | %d | %s |' % (nm, fmt(cand[k]), summ[k]['J_mean'], summ[k]['J_sd'], summ[k]['n_fail'], ', '.join(str(x['T']) for x in summ[k]['rows'])))
    md += ['', '基準＝同情境原權重兩趟平均（原權重自己的 J 也對這個平均算，代表重複波動）。選用：%s。' % pick]
    open(os.path.join(OUT, 'summary.md'), 'w').write('\n'.join(md) + '\n')
    print('\n'.join(md), flush=True)
    if '--no-launch' in sys.argv:
        return
    os.makedirs(POL, exist_ok=True)
    pc = os.path.join(POL, 'config.json')
    if not os.path.exists(pc):
        knobs = ['drive.kq', 'drive.kb'] + ['%s.%s' % (g, k) for g in ('reach', 'carry') for k in KEYS]
        cfg = dict(DEFAULT, knobs=knobs, contexts=cf['contexts'], base_mult=cand[pick], lam=10, sigma0=0.4, baseline_tags=['bf_base_c%d' % i for i in range(len(cf['contexts']))], tag_prefix='bp',
                   note='段落策略：起點＝after_fixed 選用的固定權重（%s）；基準沿用 search_fixed_1 原權重趟' % pick)
        json.dump(cfg, open(pc, 'w'), ensure_ascii=False, indent=1)
    subprocess.Popen(['/usr/bin/python3', '-u', os.path.join(HERE, 'search_fixed.py'), POL, '--gens', '5'], stdout=open(os.path.join(POL, 'search.log'), 'a'), stderr=subprocess.STDOUT,
                     cwd=ROOT, start_new_session=True, env=dict({k_: v_ for k_, v_ in os.environ.items() if k_ != 'VIRTUAL_ENV'}, PATH='/usr/bin:/bin'))
    print('policy search launched', flush=True)


if __name__ == '__main__':
    main()
