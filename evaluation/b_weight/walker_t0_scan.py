"""離線掃行人時間偏移：拿一趟無行人軌跡（假設路線不受行人影響），對 t0 0–120 算各階段最近距離。用法：walker_t0_scan.py TAG"""
import sys, os, json
import numpy as np
sys.path.insert(0, '/home/howardchen/masterthesis/evaluation/b_weight')
import seg_score as SS
tag = sys.argv[1]
w = json.load(open(os.path.join(SS.D, tag + '_d2w.json')))
rows = np.load(os.path.join(SS.D, tag + '_stub.npz'))['rows']
seg = dict(w.get('seg') or {}, walkers='1')
W, _, sc = SS._walkers(seg)
ev = {}
for e in w['events']:
    ev.setdefault(e['what'], e)
t0 = ev['d2_takeover']['t']
cuts = [('out', t0, ev['pick_app']['t']), ('grasp', ev['pick_app']['t'], ev['pick_lifted']['t']), ('bin', ev['pick_lifted']['t'], ev['pick_binned']['t']), ('stow', ev['pick_binned']['t'], ev['pick_stowed']['t'])]
Rs = rows[::5]
print(tag, 'walkers', [x['name'] for x in W], 'phases', [(n, round(b - a, 1)) for n, a, b in cuts])
for T0 in np.arange(0, 121, 2.5):
    d = np.full(len(Rs), 9.0)
    for wk in W:
        P = np.array([SS.walker_pos(wk, t + T0, sc) for t in Rs[:, 0]])
        d = np.minimum(d, np.linalg.norm(P - Rs[:, 1:3], axis=1) - float(wk['radius']))
    m = [d[(Rs[:, 0] >= a) & (Rs[:, 0] <= b)].min() for _, a, b in cuts]
    flag = ' <== bin/stow' if min(m[2], m[3]) < 1.0 and min(m[0], m[1]) > 1.0 else ''
    print('t0=%5.1f  out %.2f  grasp %.2f  bin %.2f  stow %.2f%s' % (T0, *m, flag))
