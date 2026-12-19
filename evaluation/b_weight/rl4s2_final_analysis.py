"""rl_4 第二階段最終比較分析（rl4s2w 行人＋rl4s2n 無行人）。
兩層：(1) 整段 J（同面板：同情境 F 成功趟平均為基準；失敗 3.0；另列只算成功趟）；
(2) RL 實際控制的部分：放盒＋收臂時間、這兩段行人最近距離、失敗發生在哪一段（出發／抓取／放盒／收臂）。
無效趟（設定錯誤，非策略結果）由 INVALID 排除並在輸出註明。用法：rl4s2_final_analysis.py [輸出 json]"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import seg_score as SS  # noqa: E402

B = os.path.join(os.path.dirname(os.path.dirname(HERE)), '後續研究', 'B_學習式權重')
PANELS = ['scenario_panel_rl4s2w_1', 'scenario_panel_rl4s2n_1']
INVALID = {'spf1_p1_s2_r1': 'final_logs 資料夾不存在、決策紀錄開檔例外使控制器中斷（設定錯誤）'}
SETS = ['F', 'P6', 'g0', 's2', 'h2']
SC_ORDER = ['p1', 'ctw', 'eaw', 'ebw', 'ct', 'ea', 'eb']


def phases(tag):
    """各階段時間與行人最近距離；失敗趟回傳最後進到哪一段。"""
    try:
        w = json.load(open(os.path.join(SS.D, tag + '_d2w.json')))
        rows = np.load(os.path.join(SS.D, tag + '_stub.npz'))['rows']
    except Exception:                                                 # noqa: BLE001
        return {}
    ev = {}
    for e in w['events']:
        ev.setdefault(e['what'], e)
    t0 = ev.get('d2_takeover', {}).get('t')
    if t0 is None:
        return {}
    marks = [('out', t0, 'pick_app'), ('grasp', 'pick_app', 'pick_lifted'), ('bin', 'pick_lifted', 'pick_binned'), ('stow', 'pick_binned', 'pick_stowed')]
    W, T0, scl = SS._walkers(w.get('seg'))
    Rs = rows[::5]
    d = np.full(len(Rs), 9.0)
    for wk in W:
        P = np.array([SS.walker_pos(wk, t + T0, scl) for t in Rs[:, 0]])
        d = np.minimum(d, np.linalg.norm(P - Rs[:, 1:3], axis=1) - float(wk['radius']))
    out, last = {}, None
    for nm, a, b in marks:
        ta = a if isinstance(a, float) else ev.get(a, {}).get('t')
        tb = ev.get(b, {}).get('t')
        if ta is None:
            break
        last = nm
        te = tb if tb is not None else float(Rs[-1, 0])
        m = (Rs[:, 0] >= ta) & (Rs[:, 0] <= te)
        out[nm] = dict(dur=None if tb is None else round(tb - ta, 2), dmin=round(float(d[m].min()), 3) if (W and m.any()) else None)
    out['_last'] = last
    return out



def main():
    rows = []
    for p in PANELS:
        f = os.path.join(B, p, 'runs.jsonl')
        if os.path.exists(f):
            rows += [json.loads(l) for l in open(f)]
    by = {}
    for r in rows:
        if r['tag'] in INVALID:
            continue
        by.setdefault((r['s'], r['k']), []).append(r)
    res = dict(invalid=INVALID, scen={})
    for s in SC_ORDER:
        fs = [x['res'] for x in by.get((s, 'F'), []) if x['res'].get('ok')]
        ref = None
        if fs:
            ref = dict(T_seg=np.mean([x['T_seg'] for x in fs]), jerk_base_rms=np.mean([x['jerk_base_rms'] for x in fs]), jerk_arm_rms=np.mean([x['jerk_arm_rms'] for x in fs]),
                       close_ep_mm=np.mean([x['close_ep_mm'] for x in fs if x.get('close_ep_mm')] or [1.0]))
        S = {}
        for k in SETS:
            xs = by.get((s, k), [])
            if not xs:
                continue
            Js, Jok, T, bs, dbs, fail_at = [], [], [], [], [], []
            runs = []
            for x in xs:
                r_ = x['res']
                ph = phases(x['tag'])
                if ref is not None:
                    if r_.get('ok'):
                        j = r_['T_seg'] / ref['T_seg'] + 0.3 * 0.5 * (r_['jerk_base_rms'] / ref['jerk_base_rms'] + r_['jerk_arm_rms'] / ref['jerk_arm_rms']) \
                            + 0.2 * (r_.get('close_ep_mm') or ref['close_ep_mm']) / ref['close_ep_mm']
                        if r_.get('walker_dmin') is not None and r_['walker_dmin'] < 0.30:
                            j += 0.5
                        tk = r_.get('ticks') or {}
                        if tk.get('n'):
                            j += 0.2 * 100.0 * tk['over50'] / tk['n']
                        Jok.append(j)
                    else:
                        j = 3.0
                    Js.append(j)
                if r_.get('ok'):
                    T.append(r_['T_seg'])
                    if ph.get('bin', {}).get('dur') is not None and ph.get('stow', {}).get('dur') is not None:
                        bs.append(ph['bin']['dur'] + ph['stow']['dur'])
                else:
                    fail_at.append(ph.get('_last'))
                dd = [ph[q]['dmin'] for q in ('bin', 'stow') if ph.get(q, {}).get('dmin') is not None]
                if dd:
                    dbs.append(min(dd))
                bsd = (ph['bin']['dur'] + ph['stow']['dur']) if (r_.get('ok') and ph.get('bin', {}).get('dur') is not None and ph.get('stow', {}).get('dur') is not None) else None
                runs.append(dict(tag=x['tag'], ok=bool(r_.get('ok')), J=None if (ref is None or not r_.get('ok')) else round(float(Jok[-1]), 4), T=r_.get('T_seg'),
                                 binstow=None if bsd is None else round(bsd, 2), dmin_binstow=None if not dd else round(float(min(dd)), 3), fail_at=None if r_.get('ok') else ph.get('_last')))
            S[k] = dict(n=len(xs), ok=sum(1 for x in xs if x['res'].get('ok')), J=None if not Js else round(float(np.mean(Js)), 4),
                        J_ok=None if not Jok else round(float(np.mean(Jok)), 4), T_ok=None if not T else round(float(np.mean(T)), 2),
                        binstow_s=None if not bs else round(float(np.mean(bs)), 2), dmin_binstow=None if not dbs else round(float(min(dbs)), 3),
                        fail_at=fail_at, tags=[x['tag'] for x in xs], runs=runs)
        res['scen'][s] = dict(ref_T=None if ref is None else round(float(ref['T_seg']), 2), sets=S)
    if len(sys.argv) > 1:
        json.dump(res, open(sys.argv[1], 'w'), ensure_ascii=False, indent=1)
    print('排除：', INVALID)
    print('%-4s %-3s %5s %6s %6s %6s %6s %7s %s' % ('情境', '組', '成功', 'J', 'J成功', 'T', '盒+臂s', '盒臂dmin', '失敗段'))
    for s, v in res['scen'].items():
        for k, x in v['sets'].items():
            print('%-5s %-3s %2d/%-2d %6s %6s %6s %6s %7s %s' % (s, k, x['ok'], x['n'], x['J'], x['J_ok'], x['T_ok'], x['binstow_s'], x['dmin_binstow'], ','.join(str(a) for a in x['fail_at'])))


if __name__ == '__main__':
    main()
