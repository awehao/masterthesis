#!/usr/bin/env python3
"""快速模擬：合爪時車開過站位多少、合爪 0.6 秒裡手被拖離圓柱多少、有沒有夾到。用法：看合爪.py <runs.jsonl>"""
import json, sys, numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', M + 'src/ammr_wholebody_mpc']
import door_pass_ctrl as P; K = P.K; D = M + 'evaluation/results/motm_direct/d2/'
print('| 趟 | 夾到 | 滑進去到合爪 s | 合爪時車過站位 cm | 0.6 s 手退 mm | 合爪時左右、前後 mm | 放慢了嗎 | 整趟 | 沒做完的原因 |')
for l in open(sys.argv[1]):
    r = json.loads(l); t = r['tag']; j = json.load(open(D + t + '_d2w.json')); ev = j['events']; ce = j['ctrl_events'] or []; z = np.load(D + t + '_stub.npz'); L = z[z.files[0]]
    c = [e for e in ev if e['what'] == 'pick_phase' and e.get('phase') == 'CLOSE']; ls = [e['t'] for e in ev if e['what'] == 'pick_line_start']; ps = [e for e in ce + ev if e['what'] == 'pick_pass_slow'][:1]
    if not c: print('|', t, '| 沒有合爪 |', r.get('stops'), r.get('why')); continue
    b0 = [e['app'].get('base_goal') for e in ev if e['what'] == 'pick_app' and e['t'] < c[0]['t']][-1]; k = int(np.where((L[1:, 16] < .0085) & (L[:-1, 16] >= .0085) & (L[1:, 0] > c[0]['t'] - 1.5))[0][0]) + 1
    def rel(i): q = L[i]; T = K.fk(q[1:10], 'link_tcp'); v = q[17:19] - T[:2, 3]; return 1e3 * v @ T[:2, 1], 1e3 * v @ T[:2, 2]
    a, b = rel(k), rel(k + 60); u = L[k, 1:3] - L[k - 60, 1:3]; u = u / max(np.hypot(*u), 1e-6); s = 100 * float((L[k, 1:3] - np.array(b0[:2])) @ u)
    print('| %s | %s | %.1f | %.1f | %.1f | %.1f、%.1f | %s | %s | %s |' % (t, '是' if (L[k:k + 400, 20] > 0).any() else '否', c[0]['t'] - ls[0], s, b[1] - a[1], a[0], a[1], '是（%s）' % ps[0].get('phase') if ps else '—', ('%.0f s' % r['T_mission']) if r.get('T_mission') else '—', '' if r['ok'] else str(r.get('stops')) + str(r.get('why'))))
