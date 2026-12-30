#!/usr/bin/env python3
"""快速模擬的一趟：成敗、時間、手臂急動、離人最近、離方盒最近、碰到人的時間。離人＝車中心到人中心減 0.55（車身 0.30、人 0.25），跟 Isaac 的算法一樣。
用法：看一趟.py <runs.jsonl> <清單.txt>（情況的設定從清單讀）"""
import importlib, json, os, sys
import numpy as np
M = '/home/howardchen/masterthesis/'; sys.path.insert(0, M + 'evaluation')
CFG = {l.split()[0]: l.split()[1:] for l in open(sys.argv[2]) if l.strip()}
print('| 趟 | 成功 | 關好門 s | 車停著 s | 手臂急動 | 底盤急動 | 離人最近 cm | <20 cm 的秒數 | 碰到人 s | 離方盒最近 cm |\n|---|---|---|---|---|---|---|---|---|---|')
for l in open(sys.argv[1]):
    j = json.loads(l); t = j['tag']; kv = dict(a.split('=', 1) for a in CFG.get(t, CFG.get(t.rstrip('r')))[2:] if '=' in a)
    os.environ['D2_WALKER_SPEED_SCALE'] = kv.get('D2_WALKER_SPEED_SCALE', '0.75'); os.environ['D2_WALKER_T0'] = kv.get('D2_WALKER_T0', '0')
    import walkers as W; importlib.reload(W)
    s = json.load(open(M + 'evaluation/experiments/' + kv.get('M8_SCENE_REG', '20261129_m8_house_e0b_scene.json' if kv.get('LAY') == 'B' else '20261121_m8_house_r2w3_scene.json')))
    ob = json.load(open(M + s['obstacles']['path'])); L = np.load(M + 'evaluation/results/motm_direct/d2/%s_stub.npz' % t); L = L[L.files[0]][::10]; xy = L[:, 1:3]
    d = np.min([np.hypot(*(xy - np.array([W.walker_pos(w, a) for a in L[:, 0]])).T) - w['radius'] - .30 for w in ob['walkers']], 0); dt = .1
    bx = [o for o in ob.get('static_unknown', ob.get('static', [])) if isinstance(o, dict)]; db = []
    for o in bx:
        y = np.radians(o.get('yaw_deg', 0)); e = xy - [o['x'], o['y']]; e = np.c_[np.cos(y) * e[:, 0] + np.sin(y) * e[:, 1], -np.sin(y) * e[:, 0] + np.cos(y) * e[:, 1]]; db.append(np.hypot(*np.maximum(np.abs(e) - np.array(o['size'][:2]) / 2, 0).T).min() - .30)
    sp = np.hypot(*np.diff(xy, axis=0).T) / dt; w = (L[1:, 0] > 14) & (L[1:, 0] < 14 + (j.get('T_mission') or 0)); print('|', ' | '.join(map(str, (t, '是' if j['ok'] else '否：' + ((j.get('stops') or j.get('why') or ['?'])[-1]), j.get('T_mission'), round(float((sp[w] < .02).sum() * dt), 1), round(j.get('jerk_arm_rms') or 0, 2), round(j.get('jerk_base_rms') or 0, 2), round(100 * d.min(), 1), round(float((d < .2).sum() * dt), 1), round(float((d < 0).sum() * dt), 1), round(100 * min(db), 1) if db else '—'))), '|')
