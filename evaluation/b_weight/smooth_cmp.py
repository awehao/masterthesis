#!/usr/bin/env python3
"""12/25 順暢與成功率對照：每趟一行，行駛段（DRIVE＋RETURN）三軸來回次數／車頭高頻擺動，與抽屜把手各時刻 TCP 對橫桿真值的偏差。
用法：smooth_cmp.py TAG [TAG ...]（替身趟）"""
import json
import os
import sys

import numpy as np

os.environ.setdefault('M8_SCENE_REG', '20261121_m8_house_r2w3_scene.json')
os.environ.setdefault('D2_DRAWER', '1')
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [HERE, os.path.join(HERE, 'b_weight')]
import door_exit_ctrl as XE                                           # noqa: E402
import drawer_scene as DRS                                            # noqa: E402
import osc_scan as OS                                                 # noqa: E402
K = XE.K
DRS.set_pose(*DRS.offset_pose(0.04, -0.02, 2.0))                      # 替身真實抽屜偏移（task.env D2_DRAWER_TRUE）


def off(R, t):
    r = R[min(np.searchsorted(R[:, 0], t), len(R) - 1)]
    H = DRS.handle_T(r[21])
    return 1e3 * (H[:3, :3].T @ (K.fk(r[1:10], 'link_tcp')[:3, 3] - H[:3, 3]))   # x 沿桿、y 開合軸、z 深度（mm）


def one(tag):
    R, S = OS.segs(tag)
    ev = json.load(open(os.path.join(OS.D, tag + '_d2w.json')))['events']
    n, T, hw, hv = np.zeros(3), 0.0, 0.0, 0.0
    for op, ph, a, b in S:
        if ph not in ('DRIVE', 'RETURN'):
            continue
        m = (R[:, 0] >= a) & (R[:, 0] < b)
        if m.sum() < 30:
            continue
        v = OS.ma(R[m, 11:14], 5)
        h = v - OS.ma(v, OS.HP_S / OS.DT)
        n += [OS.reversals(v[:, 0], OS.REV_B), OS.reversals(v[:, 1], OS.REV_B), OS.reversals(v[:, 2], OS.REV_W)]
        T += b - a
        hw += float((h[:, 2] ** 2).sum()) * OS.DT
        hv += float((h[:, :2] ** 2).sum()) * OS.DT
    g = {}
    nb = 0
    for e in ev:
        nb += e['what'] == 'pick_binned'
        if e['what'] == 'pick_dr_closed':
            break
        if e['what'] == 'pick_phase' and nb in (1, 2):
            g.setdefault((nb, e['phase']), e['t'])
    lab = [('開夾', 1, 'CONFIRM', 0.1), ('拉完', 1, 'UNBIND', 0.0), ('張指後', 1, 'RETREAT', 0.0), ('退0.4s', 1, 'RETREAT', 0.4), ('關夾', 2, 'CONFIRM', 0.1), ('推完', 2, 'UNBIND', 0.0)]
    print(f'== {tag} 行駛 {T:.0f} s 來回 vx {n[0]:.0f}／vy {n[1]:.0f}／車頭 {n[2]:.0f}；高頻 車頭 {1e3 * np.sqrt(hw / T):.1f} mrad/s、平移 {1e3 * np.sqrt(hv / T):.1f} mm/s')
    o = []
    for name, b_, p, d in lab:
        if (b_, p) in g:
            v = off(R, g[(b_, p)] + d)
            o.append(f'{name} {np.linalg.norm(v):.1f} [{v[0]:.1f},{v[1]:.1f},{v[2]:.1f}]')
    print('   把手偏差 mm |總|[沿桿,上下,深度]：' + ' | '.join(o))
    print('   拉完誤差', [(e['what'][-6:], e.get('err_mm')) for e in ev if e['what'] in ('pick_dr_pulled', 'pick_dr_closed_pushed')], '重抓', sum(e['what'] == 'pick_dr_regrasp_retry' for e in ev),
          '補償', [e.get('aim_mm') for e in ev if e['what'] == 'dr_aim_keep'], '停', [e.get('why') for e in ev if e['what'] in ('pick_stop', 'pass_stop')])


for tag in sys.argv[1:]:
    one(tag)
