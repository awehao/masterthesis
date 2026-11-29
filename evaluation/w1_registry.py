#!/usr/bin/env python3
"""W1 成功格寫入 plan1127/registry.csv（看板計數）：每格（策略×空間×種子）首次成功那趟 ⇒ 規劃清單 4 類操作各一列 done。
M→wb_mpc_full、S→stop_before_approach_wb_mpc；N→nominal、C→cluttered。已存在的 run_key 不重寫。"""
import csv
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import w1_summary as W                                               # noqa: E402

REG = os.path.join(HERE, 'results', 'plan1127', 'registry.csv')
METH = dict(M='wb_mpc_full', S='stop_before_approach_wb_mpc', H='holistic_qp_adapted')
SPACE = dict(N='nominal', C='cluttered')
OPS = ('door_open_close', 'cylinder_pick_store', 'drawer_open_close', 'marker_pick_store')

ok_rows, _ = W.pick_ok(W.load())
have = {r['run_key'] for r in csv.DictReader(open(REG))}
new = []
for r in ok_rows:
    for op in OPS:
        k = f"W1/W/{op}/{SPACE[r['space']]}/seed{r['seed']:02d}/{METH[r['strategy']]}"
        if k not in have:
            new.append([k, 'done', 'w1', os.path.join(HERE, 'runs', f"m8house_d2_unified_{r['run']}", 'result.json'), time.strftime('%F_%T')])
with open(REG, 'a', newline='') as f:
    csv.writer(f).writerows(new)
print('新增', len(new), '列；成功格', len(ok_rows))
