"""各階段（出發／抓取／放盒／收臂）行人最近距離：看行人是在哪段靠近機器人。用法：walker_phase.py TAG [TAG...]"""
import sys, os, json
import numpy as np
sys.path.insert(0, '/home/howardchen/masterthesis/evaluation/b_weight')
import seg_score as SS
D = SS.D
for tag in sys.argv[1:]:
    try:
        w = json.load(open(os.path.join(D, tag + '_d2w.json')))
        rows = np.load(os.path.join(D, tag + '_stub.npz'))['rows']
    except Exception as e:
        print(tag, 'missing', e); continue
    ev = {}
    for e in w['events']:
        ev.setdefault(e['what'], e)
    W, T0, sc = SS._walkers(w.get('seg'))
    if not W:
        print(tag, 'no walkers'); continue
    t0 = ev['d2_takeover']['t']
    cuts = [('out', t0, ev.get('pick_app', {}).get('t')), ('grasp', ev.get('pick_app', {}).get('t'), ev.get('pick_lifted', {}).get('t')),
            ('bin', ev.get('pick_lifted', {}).get('t'), ev.get('pick_binned', {}).get('t')), ('stow', ev.get('pick_binned', {}).get('t'), ev.get('pick_stowed', {}).get('t'))]
    Rs = rows[::5]
    d = np.full(len(Rs), 9.0)
    for wk in W:
        P = np.array([SS.walker_pos(wk, t + T0, sc) for t in Rs[:, 0]])
        d = np.minimum(d, np.linalg.norm(P - Rs[:, 1:3], axis=1) - float(wk['radius']))
    s = []
    for nm, a, b in cuts:
        if a is None or b is None:
            s.append('%s=–' % nm); continue
        m = (Rs[:, 0] >= a) & (Rs[:, 0] <= b)
        s.append('%s=%.2f(%.1fs)' % (nm, d[m].min() if m.any() else 9, b - a))
    print(tag, 't0=%s' % (w.get('seg') or {}).get('walker_t0'), ' '.join(s))
