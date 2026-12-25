#!/usr/bin/env python3
"""完整任務每趟離行人多近（12/25 避障比較）：車身（半徑 0.30 m）表面到行人表面。用法：walker_stat.py TAG [TAG …]
印：最近距離、<0.2 m 與 <0.5 m 的時間、每次靠近（<0.6 m）的時刻、行人、最近距離、當時車速。"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import seg_score as SS                                                # noqa: E402


def one(tag):
    w = json.load(open(os.path.join(SS.D, tag + '_d2w.json')))
    R = np.load(os.path.join(SS.D, tag + '_stub.npz'))['rows'][::5]
    t0 = next(e['t'] for e in w['events'] if e['what'] == 'd2_takeover')
    R = R[R[:, 0] >= t0]
    W, T0, sc = SS._walkers(w.get('seg') or dict(walkers='1', walker_speed_scale='0.75', scene=os.environ.get('M8_SCENE_REG', '20261121_m8_house_r2w3_scene.json')))   # 完整任務沒記 seg ⇒ 用 task.env 的場景與行人速度
    dt = float(np.median(np.diff(R[:, 0])))
    D = np.array([np.linalg.norm(np.array([SS.walker_pos(k, t + T0, sc) for t in R[:, 0]]) - R[:, 1:3], axis=1) - float(k['radius']) - 0.30 for k in W])
    d = D.min(0)
    v = np.r_[0, np.hypot(*np.diff(R[:, 1:3], axis=0).T) / np.maximum(np.diff(R[:, 0]), 1e-6)]
    ep, on = [], False
    for i, x in enumerate(d):
        if x < 0.6 and not on:
            a, on = i, True
        if on and (x >= 0.6 or i == len(d) - 1):
            j = a + int(np.argmin(d[a:i + 1]))
            ep.append((R[j, 0], W[int(np.argmin(D[:, j]))]['name'], float(d[j]), float(np.median(v[max(j - 10, 0):j + 10]))))
            on = False
    return dict(tag=tag, dmin=round(float(d.min()), 3), t02=round(float((d < 0.2).sum() * dt), 1), t05=round(float((d < 0.5).sum() * dt), 1), ep=ep)


if __name__ == '__main__':
    for tag in sys.argv[1:]:
        o = one(tag)
        print(f"{o['tag']:12s} 最近 {o['dmin']:.2f} m｜<0.2 m {o['t02']:.1f} s｜<0.5 m {o['t05']:.1f} s｜" + '；'.join(f'{t:.0f}s {n} {x:.2f} m（車 {v:.2f} m/s）' for t, n, x, v in o['ep']))
