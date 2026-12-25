#!/usr/bin/env python3
"""Isaac 實跑：關抽屜再夾把手（與第一次夾）閉爪完成時，TCP 相對抽屜橫桿真值的位置（工具座標：x 沿桿、y 開合軸、z 深度，＋＝更深）與是否夾到。
用法：isaac_regrasp_scan.py 起號 迄號"""
import json
import multiprocessing as mp
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
os.environ.setdefault('M8_SCENE_REG', '20261121_m8_house_r2w3_scene.json')
import door_exit_ctrl as XE                                           # noqa: E402
import drawer_scene as DRS                                            # noqa: E402
K = XE.K


def one(n):
    r = f'{HERE}/runs/m8house_d2_unified_{n}'
    try:
        ev = json.load(open(f'{r}/d2_d2w.json'))['events']
        res = json.load(open(f'{r}/result.json'))
        z = np.load(f'{r}/log.npz')
    except Exception:                                                 # noqa: BLE001
        return None
    if not any(e['what'] == 'pick_dr_regrasp_deep' for e in ev):
        return None
    c = [str(x) for x in z['cols']]
    L = z['L']
    t = L[:, c.index('t')]
    Q = L[:, [c.index(f'q{k}') for k in range(9)]]
    d = res['drawer']
    px, py, pyaw = (float(x) for x in d['pose_true'])                  # 角度單位是度
    DRS.set_pose(px, py, np.radians(pyaw))
    DL = np.array(d['log'], float)
    nb, out, hit = 0, [], None
    vis = [e.get('dq_mm') for e in ev if e['what'] == 'pick_dr_regrasp_vis']
    for e in ev:
        nb += e['what'] == 'pick_binned'
        if e['what'] == 'pick_dr_closed':
            hit = True
        if e['what'] == 'pick_phase' and e.get('phase') == 'CONFIRM' and nb == 2 and hit is None:
            i = min(np.searchsorted(t, e['t'] + 0.1), len(t) - 1)
            H = DRS.handle_T(float(np.interp(t[i], DL[:, 0], DL[:, 1])))
            T = K.fk(Q[i], 'link_tcp')
            q0 = float(np.interp(t[i] - 0.8, DL[:, 0], DL[:, 1])); q1 = float(np.interp(t[i], DL[:, 0], DL[:, 1]))
            out.append((np.round(1e3 * (H[:3, :3].T @ (T[:3, 3] - H[:3, 3])), 1).tolist(), 'er%.1f' % np.degrees(np.arccos(np.clip((np.trace(H[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1))), '推%.1f' % (1e3 * (q1 - q0))))
    return (n, '夾到' if hit else '沒關成', '視覺修正', vis, out, [e.get('why') for e in ev if e['what'] == 'pick_stop'])


if __name__ == '__main__':
    with mp.Pool(int(os.environ.get('NP', '8'))) as pool:
        for o in pool.imap(one, range(int(sys.argv[1]), int(sys.argv[2]) + 1), chunksize=4):
            if o is not None:
                print(*o)
