#!/usr/bin/env python3
"""H1 預測步數曲線彙整（run_h1.sh）：h1_summary.py [--missing "1 5 10"] [--json out.json]
N＝20：W1 M×一般空間（現行完整方法）；N＝1／5／10：evaluation/results/h1/runs.csv（WB_N＝k，全部全身求解器同步改步數）。
--missing：主輪後要補跑的格（每行「步數 種子」）：該步數主輪有 ≥1 成功、該格尚無成功、嘗試 < 3。"""
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import w1_summary as W1                                              # noqa: E402

RUNS = os.path.join(HERE, 'results', 'h1', 'runs.csv')
MAX_ATT = 3


def load_h1():
    if not os.path.exists(RUNS):
        return []
    return [dict(W1.load_one(int(r[0]), 'M', 'N', int(r[2])), N=int(r[1])) for r in csv.reader(open(RUNS)) if r]


SYS_FAIL = ('not_ready', 'no_data', '分析失敗')                        # 同 w2_summary.SYS_FAIL


def is_sys(r):
    """系統失敗：分析判定含 SYS_FAIL，或運行器離開碼 71（例外 partial，如導航節點未就緒）／72（Isaac 啟動卡住）。"""
    if any(x in str(r['verdict']) for x in SYS_FAIL):
        return True
    o = os.path.join(os.path.dirname(HERE), 'mission', 'logs', f"isaac_{r['run']}.out")
    if os.path.exists(o):
        ls = [l_.strip() for l_ in open(o, errors='replace') if l_.startswith('rc=')]
        return bool(ls) and ls[-1] in ('rc=71', 'rc=72')
    return False


def missing(ns):
    """要補跑的格：(a) 只有系統失敗、沒有有效嘗試（不論該 N 有無成功）；(b) 該 N 主輪有成功、該格尚無成功（任務失敗補到成功）；總嘗試 < 3。"""
    rows = load_h1()
    out = []
    for n in ns:
        rs = [r for r in rows if r['N'] == n]
        any_ok = any(r['verdict'] == 'OK' for r in rs)
        for k in range(1, 11):
            c = [r for r in rs if r['seed'] == k]
            if not c or any(r['verdict'] == 'OK' for r in c) or len(c) >= MAX_ATT:
                continue
            if all(is_sys(r) for r in c) or any_ok:
                out.append(f'{n} {k}')
    return out


def registry():
    """N＝5／10 成功格寫入 plan1127/registry.csv；鍵同規劃清單（每趟整任務同時含圓柱與抽屜兩案例）。"""
    import time
    reg = os.path.join(HERE, 'results', 'plan1127', 'registry.csv')
    have = {r['run_key'] for r in csv.DictReader(open(reg))}
    meth = {5: 'wb_other_multistep_horizon_1', 10: 'wb_other_multistep_horizon_2'}
    new = []
    for r in sorted(load_h1(), key=lambda r: r['run']):
        if r['verdict'] != 'OK' or r['N'] not in meth:
            continue
        for task in ('cylinder_pick_store', 'drawer_open_close'):
            key = f"H1/W/{task}/nominal/seed{r['seed']:02d}/{meth[r['N']]}"
            if key not in have:
                have.add(key)
                new.append([key, 'done', 'h1', os.path.join('evaluation', 'runs', f"m8house_d2_unified_{r['run']}", 'result.json'), time.strftime('%F_%T')])
    with open(reg, 'a', newline='') as f:
        csv.writer(f).writerows(new)
    print('H1 registry 新增', len(new))


if __name__ == '__main__':
    if '--registry' in sys.argv:
        registry()
        sys.exit(0)
    if '--missing' in sys.argv:
        i = sys.argv.index('--missing')
        ns = [int(x) for x in (sys.argv[i + 1] if len(sys.argv) > i + 1 else '1 5 10').split()]
        print('\n'.join(missing(ns)))
        sys.exit(0)
    for r in load_h1():
        print(r['run'], 'N=%d' % r['N'], 'seed', r['seed'], r['verdict'], r.get('mission_s'))
