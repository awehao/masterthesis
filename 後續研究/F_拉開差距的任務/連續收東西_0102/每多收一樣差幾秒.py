"""用補驗的 40 對（新版、停車操作，同情況）拆每一段差幾秒：穿門後→圓柱放進盒、→筆放進盒／關好抽屜、→關好門、→回到起點。
「收一個圓柱」＝穿門後到開始伸向抽屜把手（包含收手臂和開過去）。只讀紀錄。用法：專案根目錄 python3 這支。"""
import json, statistics as st
B = '後續研究/F_拉開差距的任務/行人時間範圍_0101'
R = {g: {json.loads(l)['seed']: json.loads(l) for l in open(f'{B}/{f}/isaac.jsonl')} for g, f in (('新版', 'new'), ('停車', 'stop'))}


def ev(run):
    d = json.load(open(f'evaluation/runs/m8house_d2_unified_{run}/d2_d2w.json')); o = {}
    for e in d['events'] + (d.get('ctrl_events') or []):
        if e.get('t') is not None: o.setdefault(e['what'], []).append(e['t'])
    return {k: sorted(set(v)) for k, v in o.items()}


S = {}
for g in R:
    for s, d in R[g].items():
        m = d['marks']; k = ('takeover', 'pass_start', 'cyl_binned', 'pen_binned', 'dr_closed', 'door_closed', 'end')
        if not all(m.get(x) for x in k): continue
        e = ev(d['run']); dr = max(m['pen_binned'], m['dr_closed'])
        r = {'開門': m['pass_start'] - m['takeover'], '穿門到圓柱放好': m['cyl_binned'] - m['pass_start'], '圓柱放好到抽屜關好': dr - m['cyl_binned'], '抽屜到關好門': m['door_closed'] - dr, '關好門到起點': m['end'] - m['door_closed'], '整趟': m['end'] - m['takeover']}
        a = [x for x in e.get('pick_app', []) if x > m['cyl_binned']]                # 開始伸向抽屜把手＝收完圓柱、開到抽屜前
        if a: r['收一個圓柱（穿門到伸向抽屜）'] = a[0] - m['pass_start']; r['抽屜（伸向把手到關好）'] = dr - a[0]
        S.setdefault(g, {})[s] = r
c = sorted(set(S['新版']) & set(S['停車'])); print('兩邊都做完', len(c), '種')
for k in ('開門', '穿門到圓柱放好', '收一個圓柱（穿門到伸向抽屜）', '抽屜（伸向把手到關好）', '圓柱放好到抽屜關好', '抽屜到關好門', '關好門到起點', '整趟'):
    q = [s for s in c if k in S['新版'][s] and k in S['停車'][s]]
    if not q: print(k, '沒有資料'); continue
    print(f"{k:14s} 新版 {st.median(S['新版'][s][k] for s in q):6.1f}  停車 {st.median(S['停車'][s][k] for s in q):6.1f}  差（成對中位） {st.median(S['新版'][s][k] - S['停車'][s][k] for s in q):+6.1f}  n={len(q)}")
