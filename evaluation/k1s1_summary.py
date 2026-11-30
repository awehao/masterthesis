#!/usr/bin/env python3
"""選配 K1／S1 彙整：k1s1_summary.py [--registry]
每個種子取「第一次非系統失敗」的嘗試（系統失敗＝Isaac 啟動卡住 rc=72／例外 rc=71／缺控制紀錄／控制器沒有停止原因的 not_ready）；任務失敗是結果。
K1＝移除門扇硬位姿列（DOOR_CL_ROWS=0），對照 W1 一般空間 M；S1＝最近可行選位（S1_NEAREST=1），對照同上。"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import w1_summary as W                                               # noqa: E402

R = os.path.join(HERE, 'results')


def is_sys(n):
    D = os.path.join(HERE, 'runs', f'm8house_d2_unified_{n}')
    o = os.path.join(os.path.dirname(HERE), 'mission', 'logs', f'isaac_{n}.out')
    rc = (open(o, errors='ignore').read().strip().splitlines() or [''])[-1] if os.path.exists(o) else ''
    if rc in ('rc=71', 'rc=72') or not os.path.exists(D + '/log.npz') or not os.path.exists(D + '/d2_d2w.json'):
        return True
    wg = json.load(open(D + '/d2_d2w.json')).get('wg') or {}
    wl = open(D + '/world.log', errors='ignore').read() if os.path.exists(D + '/world.log') else ''
    return wg.get('stop') is None and 'not_ready' in wl and not os.path.exists(D + '/never')


def stop_of(n):
    D = os.path.join(HERE, 'runs', f'm8house_d2_unified_{n}')
    try:
        st = (json.load(open(D + '/d2_d2w.json')).get('wg') or {}).get('stop') or {}
    except Exception:                                                 # noqa: BLE001
        return None
    return dict(why=st.get('why'), clear_bad=st.get('clear_bad'), shell_bar_mm=round(1e3 * float((st.get('at') or {}).get('shell_bar', float('nan'))), 1) if st.get('at') else None,
                ctrl_t=st.get('t'), phase=st.get('phase'))


def load(name):
    p = os.path.join(R, name, 'runs.csv')
    rows = []
    for x in (csv.reader(open(p)) if os.path.exists(p) else []):
        n, k = int(x[0]), int(x[3])
        r = W.load_one(n, 'M', 'N', k)
        rows.append(dict(r, sys=is_sys(n), stop=stop_of(n)))
    return rows


def first_valid(rows):
    out, extra = {}, []
    for r in sorted(rows, key=lambda r: r['run']):
        if r['sys']:
            continue
        if r['seed'] not in out:
            out[r['seed']] = r
        else:
            extra.append(r)
    return out, extra


def summary():
    w1 = [r for r in W.pick_ok(W.load())[0] if r['strategy'] == 'M' and r['space'] == 'N']
    S = dict(w1_M_N=dict(n=len(w1), mission_mean=round(float(np.mean([r['mission_s'] for r in w1])), 1)))
    for name in ('k1', 's1'):
        rows = load(name)
        fv, extra = first_valid(rows)
        ok = [r for r in fv.values() if r['verdict'] == 'OK']
        S[name] = dict(attempts=len(rows), sys_fail=sum(r['sys'] for r in rows), seeds=len(fv), ok_first=len(ok),
                       mission_mean_ok=round(float(np.mean([r['mission_s'] for r in ok])), 1) if ok else None,
                       per_seed={k: dict(run=r['run'], verdict=r['verdict'], mission_s=r.get('mission_s'), stop=r['stop']) for k, r in sorted(fv.items())},
                       extra_after_valid=[dict(run=r['run'], seed=r['seed'], verdict=r['verdict'], mission_s=r.get('mission_s')) for r in extra])
    return S


def registry():
    import time
    reg = os.path.join(R, 'plan1127', 'registry.csv')
    have = {r['run_key'] for r in csv.DictReader(open(reg))}
    new = []
    for name, ops, meth in (('k1', ('door_open_close',), 'wb_no_door_pose_tube'), ('s1', ('door_open_close', 'cylinder_pick_store', 'drawer_open_close', 'marker_pick_store'), 'wb_nearest_feasible_base')):
        fv, _ = first_valid(load(name))
        for k, r in sorted(fv.items()):
            for op in ops:
                key = f"{name.upper()}/W/{op}/nominal/seed{k:02d}/{meth}"
                if key not in have:
                    have.add(key)
                    new.append([key, 'done', name, os.path.join('evaluation', 'runs', f"m8house_d2_unified_{r['run']}", 'result.json'), time.strftime('%F_%T')])
    with open(reg, 'a', newline='') as f:
        csv.writer(f).writerows(new)
    print('K1/S1 registry 新增', len(new))


if __name__ == '__main__':
    if '--registry' in sys.argv:
        registry()
    else:
        print(json.dumps(summary(), ensure_ascii=False, indent=1))
