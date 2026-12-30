"""快速模擬裡被行人碰到的那些趟：哪個行人、第幾秒、車子當時多快、在做什麼。用法：碰撞當下.py <清單.txt>"""
import importlib, json, os, sys
import numpy as np
M = '/home/howardchen/masterthesis/'; sys.path.insert(0, M + 'evaluation'); D = M + 'evaluation/results/motm_direct/d2/'
print('| 趟 | 行人 | 第幾秒 | 車速 m/s | 碰前 3 秒車走了 m | 行人速度 m/s | 車在哪 | 行人往車子走的分量 | 做到哪 |\n|---|---|---|---|---|---|---|---|---|')
for l in open(sys.argv[1]):
    c = l.split()
    if not c: continue
    for t in (c[0], c[0] + 'r'):
        if not os.path.exists(D + t + '_stub.json'): continue
        j = json.load(open(D + t + '_stub.json')); a = str(j.get('abort'))
        if 'walker' not in a: continue
        kv = dict(x.split('=', 1) for x in c[2:] if '=' in x); os.environ['D2_WALKER_SPEED_SCALE'] = kv.get('D2_WALKER_SPEED_SCALE', '0.75'); os.environ['D2_WALKER_T0'] = kv.get('D2_WALKER_T0', '0')
        import walkers as W; importlib.reload(W)
        s = json.load(open(M + 'evaluation/experiments/' + kv['M8_SCENE_REG'])); ob = json.load(open(M + s['obstacles']['path'])); w = next(x for x in ob['walkers'] if x['name'] == a.split(':')[1])
        z = np.load(D + t + '_stub.npz'); L = z[z.files[0]]; e = L[-1]; b = L[max(len(L) - 300, 0):]; v = float(np.hypot(*(L[-1, 1:3] - L[-20, 1:3])) / (L[-1, 0] - L[-20, 0])); p = W.walker_pos(w, e[0]); vw = W.walker_vel(w, e[0]); d = e[1:3] - p; d = d / max(np.hypot(*d), 1e-6)
        try: ev = json.load(open(D + t + '_d2w.json')); ev = [x['what'] for x in ev['events'] + (ev.get('ctrl_events') or [])][-1]
        except Exception: ev = ''
        stage = '抓著門把' if e[15] else '還沒抓門把' if e[10] < .02 else '開門之後'
        print('|', ' | '.join(map(str, (t, a.split(':', 1)[1], round(e[0], 1), round(v, 2), round(float(np.hypot(*np.diff(b[:, 1:3], axis=0).T).sum()), 2), round(float(np.hypot(*vw)), 2), np.round(e[1:3], 2).tolist(), round(float(vw @ d), 2), stage))), '|')
