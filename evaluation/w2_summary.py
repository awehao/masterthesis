#!/usr/bin/env python3
"""W2 全身控制消融彙整：w2_summary.py [--json out.json]
配置：A＝完整方法（W1 M×一般空間，每種子首次成功那趟）；B 偏置固定、C 關 TCP 有界積分補償、D＝B＋C、E 直接積分模型、F 預測一步（run_w2.sh）。
逐趟：seed_batch_analyze（判定、marks ⇒ 各段時間，同 w1_summary.OPS）＋ world.log 每次閉爪的 TCP 位置／姿態誤差（pick_phase CLOSE 的 ep_mm／er_deg，
依最近一次 pick_app 的 kind 歸類：cyl 圓柱、drawer 抽屜把手、marker 筆、dr_close 關抽屜把手、door_close 回程門把）與閉爪次數（重夾）。
比較：各配置首次嘗試完成率；兩者都成功的同種子 配置 − A 的段時間與閉爪誤差（Wilcoxon，n≥6）。"""
import csv
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import w1_summary as W1                                              # noqa: E402

CFGS = ['A', 'B', 'C', 'D', 'E', 'F']
NAME = dict(A='A 完整方法', B='B 偏置固定', C='C 關 TCP 積分補償', D='D 偏置固定＋關積分', E='E 直接積分模型', F='F 預測一步')
KINDS = ['cyl', 'drawer', 'marker', 'dr_close', 'door_close']
KNAME = dict(cyl='圓柱', drawer='抽屜把手', marker='筆', dr_close='關抽屜把手', door_close='回程門把')
_APP = re.compile(r'"what": "pick_app", "app": \{(.*)')
_KIND = re.compile(r'"kind": "([a-z_]+)"')
_CLOSE = re.compile(r'"what": "pick_phase", "ctrl_t": [0-9.]+, "phase": "CLOSE", "ep_mm": ([0-9.]+), "er_deg": ([0-9.]+)')


def close_errs(run):
    """world.log：每類抓取的第一次閉爪誤差與閉爪次數。"""
    out, kind = {}, None
    p = os.path.join(HERE, 'runs', f'm8house_d2_unified_{run}', 'world.log')
    if not os.path.exists(p):
        return out
    for ln in open(p, errors='replace'):
        m = _APP.search(ln)
        if m:
            k = _KIND.search(m.group(1)[:200])
            kind = k.group(1) if k else 'cyl'
            continue
        m = _CLOSE.search(ln)
        if m and kind:
            o = out.setdefault(kind, dict(n_close=0))
            o['n_close'] += 1
            if o['n_close'] == 1:
                o.update(ep_mm=float(m.group(1)), er_deg=float(m.group(2)))
    return out


def stop_why(run):
    """seed_batch_analyze 判不出原因（unknown）時，讀控制紀錄 d2_d2w.json 的受控停止原因（如門把插入 lock_budget_exceeded_no_close）。"""
    try:
        d = json.load(open(os.path.join(HERE, 'runs', f'm8house_d2_unified_{run}', 'd2_d2w.json')))
        st = (d.get('late') or {}).get('stop') or (d.get('wg') or {}).get('stop') or {}
        return st.get('why'), st.get('phase')
    except Exception:                                                 # noqa: BLE001
        return None, None


def row_of(run, cfg, seed):
    r = W1.load_one(run, 'M', 'N', seed)
    r.update(cfg=cfg, close=close_errs(run))
    if 'unknown' in str(r['verdict']):
        w, ph = stop_why(run)
        if w:
            r['verdict'] = f'FAIL {w}（{ph}）'
    return r


def load():
    rows = []
    ok_w1, _ = W1.pick_ok(W1.load())
    for r in ok_w1:                                                   # A：W1 M×一般，每種子首次成功
        if r['strategy'] == 'M' and r['space'] == 'N':
            rows.append(dict(r, cfg='A', close=close_errs(r['run'])))
    p = os.path.join(HERE, 'results', 'w2', 'runs.csv')
    if os.path.exists(p):
        for x in csv.reader(open(p)):
            rows.append(row_of(int(x[0]), x[1], int(x[2])))
    return rows


def summarize(rows):
    from scipy.stats import wilcoxon
    S = {}
    first = {}
    for r in sorted(rows, key=lambda r: r['run']):                   # 每配置×種子的首次嘗試
        first.setdefault((r['cfg'], r['seed']), r)
    okr = {}
    for r in sorted(rows, key=lambda r: r['run']):                   # 每配置×種子的首次成功
        if r['verdict'] == 'OK':
            okr.setdefault((r['cfg'], r['seed']), r)
    for c in CFGS:
        f_ = [r for (cc, _), r in first.items() if cc == c]
        o_ = [r for (cc, _), r in okr.items() if cc == c]
        S[c] = dict(name=NAME[c], seeds=len(f_), first_ok=sum(r['verdict'] == 'OK' for r in f_),
                    first_fail=[f"{r['seed']}:{r['verdict']}" for r in f_ if r['verdict'] != 'OK'],
                    mission_mean=round(float(np.mean([r['mission_s'] for r in o_])), 1) if o_ else None,
                    ops={lab: (round(float(np.mean(v)), 1) if v else None) for lab in [o[2] for o in W1.OPS]
                         for v in [[r['ops'][lab]['t'] for r in o_ if r['ops'][lab].get('t') is not None]]},
                    close={k: dict(ep_mm=round(float(np.mean(e)), 2) if e else None, er_deg=round(float(np.mean(g)), 2) if g else None,
                                   regrasp=sum(n > 1 for n in m), n=len(e))
                           for k in KINDS
                           for e, g, m in [([r['close'][k]['ep_mm'] for r in o_ if k in r['close']],
                                            [r['close'][k]['er_deg'] for r in o_ if k in r['close']],
                                            [r['close'][k]['n_close'] for r in o_ if k in r['close']])]})
        if c == 'A':
            continue
        for key, get in ([('整趟', lambda r: r['mission_s'])] + [(o[2], (lambda lab: lambda r: r['ops'][lab].get('t'))(o[2])) for o in W1.OPS]
                         + [(f'閉爪誤差 {KNAME[k]}', (lambda k: lambda r: r['close'].get(k, {}).get('ep_mm'))(k)) for k in KINDS]):
            d = []
            for sd in range(1, 11):
                a_, b_ = okr.get(('A', sd)), okr.get((c, sd))
                if a_ and b_ and get(a_) is not None and get(b_) is not None:
                    d.append(get(b_) - get(a_))
            o = dict(n=len(d))
            if d:
                o.update(mean=round(float(np.mean(d)), 2), median=round(float(np.median(d)), 2))
                if len(d) >= 6 and any(abs(v) > 1e-9 for v in d):
                    o['wilcoxon_p'] = round(float(wilcoxon(d).pvalue), 4)
            S[f'paired|{c}-A|{key}'] = o
    return S


SYS_FAIL = ('not_ready', 'no_data', '分析失敗')                         # 系統失敗（補跑、不計入消融結果）
METH = dict(B='wb_fixed_bias', C='wb_no_tcp_integral', D='wb_fixed_bias_no_tcp_integral', E='wb_direct_rate_fixed_model_no_tcp_integral', F='wb_horizon_1')


def registry(rows):
    """W2 有效趟（非系統失敗）寫入 plan1127/registry.csv：規劃清單每配置×種子 2 列（圓柱、抽屜）。"""
    import time
    reg = os.path.join(HERE, 'results', 'plan1127', 'registry.csv')
    have = {r['run_key'] for r in csv.DictReader(open(reg))}
    new = []
    for r in rows:
        if r['cfg'] == 'A' or any(x in str(r['verdict']) for x in SYS_FAIL):
            continue
        for case in ('cylinder_pick_store', 'drawer_open_close'):
            k = f"W2/W/{case}/nominal/seed{r['seed']:02d}/{METH[r['cfg']]}"
            if k not in have:
                have.add(k)
                new.append([k, 'done', 'w2', os.path.join(HERE, 'runs', f"m8house_d2_unified_{r['run']}", 'result.json'), time.strftime('%F_%T')])
    with open(reg, 'a', newline='') as f:
        csv.writer(f).writerows(new)
    print('W2 registry 新增', len(new))


def missing(rows, max_att=3):
    """還沒有有效趟（非系統失敗）的 配置×種子，且嘗試次數 < max_att：印「配置 種子 已試次數」（run_w2_fill.sh 用）。"""
    att, valid = {}, set()
    for r in rows:
        if r['cfg'] == 'A':
            continue
        c = (r['cfg'], r['seed'])
        att[c] = att.get(c, 0) + 1
        if not any(x in str(r['verdict']) for x in SYS_FAIL):
            valid.add(c)
    for c in sorted(att):
        if c not in valid and att[c] < max_att:
            print(c[0], c[1], att[c])


def main():
    rows = load()
    if '--missing' in sys.argv:
        missing(rows)
        return
    if '--registry' in sys.argv:
        registry(rows)
        return
    for r in sorted(rows, key=lambda r: (r['cfg'], r['seed'], r['run'])):
        print(r['cfg'], r['seed'], r['run'], r['verdict'], r['mission_s'], {KNAME[k]: (v.get('ep_mm'), v['n_close']) for k, v in r['close'].items() if k in KNAME})
    S = summarize(rows)
    for k, v in S.items():
        print(k, v)
    if '--json' in sys.argv:
        json.dump(dict(runs=rows, summary=S), open(sys.argv[sys.argv.index('--json') + 1], 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
