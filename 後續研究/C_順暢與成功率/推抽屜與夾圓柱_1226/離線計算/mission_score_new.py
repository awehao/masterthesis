#!/usr/bin/env python3
"""後續研究 B：完整住宅任務替身（mission/launch/run_stub.sh）一趟的評分，用來比「整趟原權重」vs「分任務查表」。
用法：python3 mission_score.py TAG [TAG ...] [--append 檔案.jsonl]
成功判定同 seed_batch_analyze：回程關門完成（pick_door_closed）、放盒 ≥2 次（圓柱＋筆）、回到起點 0.6 m 內、沒有世界／替身中止。
時間都是模擬秒、從起點交權（d2_takeover）起算；各操作段同 w1_summary.OPS（起始事件沒出現＝未嘗試）。
平順：同 seg_score（0.25 s 移動平均後的底盤加加速度、手臂關節加加速度 RMS），整趟與各操作段分開算。"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import seg_score as SS                                                # noqa: E402

D = SS.D
OPS = [('takeover', 'pass_start', 'door'), ('pass_start', 'cyl_binned', 'cyl'), ('cyl_binned', 'pen_binned', 'drawer_pen'),
       ('pen_binned', 'dr_closed', 'drawer_close'), ('dr_closed', 'door_closed', 'return_door'), ('door_closed', 'end', 'home')]


def _smooth(R):
    if len(R) <= 60:
        return {}
    dt = 0.01
    th, tw = R[:, 3], R[:, 11:14]
    V = np.c_[np.cos(th) * tw[:, 0] - np.sin(th) * tw[:, 1], np.sin(th) * tw[:, 0] + np.cos(th) * tw[:, 1]]
    Vs = SS._ma(V, SS.SMOOTH_K)
    qd = SS._ma(np.diff(R[:, 4:10], axis=0) / dt, SS.SMOOTH_K)
    return dict(jerk_base_rms=round(float(np.sqrt((np.linalg.norm(np.diff(Vs, n=2, axis=0) / dt ** 2, axis=1) ** 2).mean())), 3),
                jerk_arm_rms=round(float(np.sqrt(((np.diff(qd, n=2, axis=0) / dt ** 2) ** 2).sum(1).mean())), 3))


def score(tag):
    w = json.load(open(os.path.join(D, tag + '_d2w.json')))
    st = json.load(open(os.path.join(D, tag + '_stub.json')))
    rows = np.load(os.path.join(D, tag + '_stub.npz'))['rows']
    ev, n_bin = {}, 0
    for e in w['events']:
        if e['what'] == 'pick_binned':
            n_bin += 1
            ev.setdefault('cyl_binned' if n_bin == 1 else ('pen_binned' if n_bin == 2 else 'bin%d' % n_bin), e)
        ev.setdefault(e['what'], e)
    t0 = (ev.get('d2_takeover') or ev.get('d2_prepare') or {}).get('t')
    d_end = float(np.hypot(rows[-1, 1] - rows[0, 1], rows[-1, 2] - rows[0, 2]))
    why = []
    if 'pick_door_closed' not in ev:
        why.append('no_door_closed')
    if n_bin < 2:
        why.append('binned_%d' % n_bin)
    if d_end >= 0.6:
        why.append('not_home_%.2f' % d_end)
    if w.get('aborted') is not None:
        why.append('world_abort:' + str(w['aborted'].get('why')))
    if st.get('abort'):
        why.append('stub_abort:' + str(st['abort']))
    stops = [str(e.get('why')) for e in w['events'] if e['what'] in ('pick_stop', 'tail_started') and e.get('why')]
    out = dict(tag=tag, seg=w.get('seg'), ok=not why, why=why, stops=stops[-3:], n_binned=n_bin, d_end=round(d_end, 3))
    if t0 is None:
        return out
    marks = dict(takeover=t0, pass_start=(ev.get('pass_start') or {}).get('t'), cyl_binned=(ev.get('cyl_binned') or {}).get('t'),
                 pen_binned=(ev.get('pen_binned') or {}).get('t'), dr_closed=(ev.get('pick_dr_closed') or {}).get('t'),
                 door_closed=(ev.get('pick_door_closed') or {}).get('t'), end=(ev.get('world_end') or {}).get('t'))
    out['marks'] = {k: (None if v is None else round(float(v) - t0, 2)) for k, v in marks.items()}
    out['T_mission'] = out['marks']['door_closed'] if out['ok'] else None   # 交權 → 回程關門完成（之後只剩回起點的導航）
    out['T_end'] = out['marks']['end']
    ops = {}
    if marks['pen_binned'] is not None and marks['dr_closed'] is not None and marks['dr_closed'] < marks['pen_binned']:   # 12/26 夾著筆就把抽屜推好（DR_PUSH_CLOSE）：筆後來才邊走邊放盒 ⇒ 取筆段算到抽屜關好、關抽屜段＝0
        marks['pen_binned'] = marks['dr_closed']; out['pushed'] = True
    for a, b, lab in OPS:
        if marks.get(a) is None:
            ops[lab] = dict(state='none')
        elif marks.get(b) is None:
            ops[lab] = dict(state='fail')
        else:
            R = rows[(rows[:, 0] >= marks[a]) & (rows[:, 0] <= marks[b])]
            ops[lab] = dict(state='done', t=round(float(marks[b]) - float(marks[a]), 2), **_smooth(R))
    out['ops'] = ops
    t1 = marks['end'] if marks['end'] is not None else float(rows[-1, 0])
    out.update(_smooth(rows[(rows[:, 0] >= t0) & (rows[:, 0] <= t1)]))
    mc = w.get('meas_clear_min') or {}
    out['clear_min'] = {k: round(float(v), 4) for k, v in mc.items()}
    zl = np.load(os.path.join(D, tag + '_d2w.npz'))
    LG = [json.loads(x) for x in zl['log']]
    rt = np.array([r['roundtrip_ms'] for r in LG if r.get('roundtrip_ms') is not None], float)
    if len(rt):
        out['ticks'] = dict(n=int(len(rt)), over50=int((rt > 50).sum()), p99=round(float(np.percentile(rt, 99)), 1))
    out['wall_s'] = w.get('wall_s')
    return out


def main():
    a = sys.argv[1:]
    app = None
    if '--append' in a:
        i = a.index('--append'); app = a[i + 1]; del a[i:i + 2]
    for tag in a:
        try:
            r = score(tag)
        except Exception as e:                                        # noqa: BLE001
            r = dict(tag=tag, ok=False, why=['score_error:' + repr(e)[:200]])
        ops = r.get('ops') or {}
        print('%-12s ok=%-5s T=%-7s jb=%-6s ja=%-7s %s | %s' % (tag, r.get('ok'), r.get('T_mission'), r.get('jerk_base_rms'), r.get('jerk_arm_rms'),
              ' '.join('%s=%s' % (k, v.get('t', v.get('state'))) for k, v in ops.items()), ','.join(r.get('why') or [])))
        if app:
            with open(app, 'a') as f:
                f.write(json.dumps(r, ensure_ascii=False) + '\n')


if __name__ == '__main__':
    main()
