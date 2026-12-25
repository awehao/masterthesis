#!/usr/bin/env python3
"""如果底盤位置改用里程計（輪子編碼器、＋IMU），每次抓取時手會差多少（12/26，Howard 問 D435i 的 IMU 能不能拿來定位）。

現在的 Isaac 任務，全身控制器讀的是模擬器的底盤真值。這裡不重跑：拿實跑的底盤軌跡，從「最後一次看到目標」到「閉爪」這段，
用 odom_err.py 的誤差模型積分，算閉爪時手會偏多少（控制器以為手在目標上時，真正的手在哪）。
  看的方式：once＝現在的做法（伸手前看一次）；look＝伸手途中一直看，直到手離閉爪位置 0.23 m（再近手腕相機就看不到把手）
  里程計：base＝同 Gazebo 那批的假設（前進 2%、側移 5%、轉向 3%、隨機滑移 2 cm/√m）；cal＝校正得很好（0.5%、1%、3%、0.5 cm/√m）
用法（要先帶 mission/config/task.env；PYTHONPATH=src/ammr_wholebody_mpc）：odom_grasp.py <趟號,趟號,…>"""
import json
import os
import sys

import numpy as np

E = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [E + '/motm_b', E]
os.chdir(E)
from odom_err import OdomErr                                          # noqa: E402
import door_drawer_ctrl as DC                                         # noqa: E402

K = DC.P.K
CASES = (('現在：伸手前看一次', 'once', 'base', 'wheel_imu'), ('一直看到看不見為止', 'look', 'base', 'wheel_imu'),
         ('一直看＋里程計校正好', 'look', 'cal', 'wheel'), ('一直看＋校正好＋IMU', 'look', 'cal', 'wheel_imu'))
CAL = dict(ODOM_SX='0.005', ODOM_SY='0.01', ODOM_K='0.005')


def T2(p):
    c, s = np.cos(p[2]), np.sin(p[2])
    return np.array([[c, -s, p[0]], [s, c, p[1]], [0, 0, 1.0]])


def spans(n):
    """[(名稱, 最後一次看到目標的時刻, 閉爪時刻)]、100 Hz 紀錄"""
    R = os.path.join(E, 'runs', 'm8house_d2_unified_%d' % n)
    S, W = json.load(open(R + '/sup.json'))['events'], json.load(open(R + '/d2_d2w.json'))['events']
    f = lambda A, k, a=0.0, b=1e9: [e for e in A if e.get('what') == k and a <= e['t'] <= b]   # noqa: E731
    out = []
    b = f(W, 'bind_committed')
    v = f(S, 'estimate_set', 0, b[0]['t']) if b else []
    if v:
        out.append(('門把（開門）', v[-1].get('t_obs', v[-1]['t']), b[0]['t']))
    cl, task = [], None
    for e in W:
        if e['what'] == 'pick_app' and (e.get('app') or {}).get('kind') not in ('observe', 'dr_close_vis', 'dr_hold'):
            task = (e.get('app') or {}).get('kind')
        elif e['what'] == 'pick_phase' and e.get('phase') == 'CLOSE':
            cl.append((task, e['t']))
    for nm, kd, ev in (('圓柱', None, 'pick_estimate'), ('抽屜把手（開）', 'drawer', 'dr_handle_vision'), ('筆', 'marker', 'dr_marker_estimate'),
                       ('抽屜把手（關）', 'dr_close', 'dr_close_vis_upd'), ('門把（回程關門）', 'door_close', 'door_leaf_vision')):
        t = [x[1] for x in cl if x[0] == kd]
        v = f(S, ev, 0, t[0]) if t else []
        if v:
            out.append((nm, v[-1]['t'], t[0]))
    return out, np.load(R + '/log.npz')['L'][:, :10]


def main():
    A = {}
    for n in map(int, sys.argv[1].split(',')):
        sp, B = spans(n)
        for nm, a, b in sp:
            Z = B[(B[:, 0] >= min(a, b - 12.0)) & (B[:, 0] <= b)]
            tcp3 = np.array([K.fk(q, 'link_tcp')[:3, 3] for q in Z[::5, 1:]])
            far = np.nonzero(np.linalg.norm(tcp3 - tcp3[-1], axis=1) >= 0.23)[0]
            t_l = max(a, Z[::5][far[-1], 0]) if len(far) else a
            tcp = np.r_[tcp3[-1, :2], 1.0]
            o_ = A.setdefault(nm, {})
            for md, t0 in (('once', a), ('look', t_l)):
                P = Z[Z[:, 0] >= t0][::2, :4]                         # 50 Hz
                o_.setdefault('d_' + md, []).append((b - t0, float(np.hypot(*np.diff(P[:, 1:3], axis=0).T).sum())))
                for nm_, md_, er, sen in CASES:
                    if md_ != md:
                        continue
                    os.environ.update(CAL if er == 'cal' else dict(ODOM_SX='0.02', ODOM_SY='0.05', ODOM_K='0.02'))
                    for s in range(60):
                        o = OdomErr(sen, seed=s)
                        for r in P:
                            x = o.step(*r)[:3]
                        M = T2(P[-1, 1:]) @ np.linalg.inv(T2(x))
                        o_.setdefault(nm_, []).append(1000 * float(np.hypot(*((M @ tcp) - tcp)[:2])))
    print('閉爪時手差（中位／95%），單位 mm；閉爪門檻 5 mm\n| 抓什麼 | ' + ' | '.join('%s' % c[0] for c in CASES) + ' |\n|---|' + '---|' * len(CASES))
    for nm, v in A.items():
        print('| %s | %s |' % (nm, ' | '.join('%.0f／%.0f' % tuple(np.percentile(v[c[0]], [50, 95])) for c in CASES)))
    print('\n| 抓什麼 | 現在：最後看到 → 閉爪 | 這段車開了 | 一直看：看不見 → 閉爪 | 這段車開了 |\n|---|---|---|---|---|')
    for nm, v in A.items():
        o, l = np.mean(v['d_once'], 0), np.mean(v['d_look'], 0)      # noqa: E741
        print('| %s | %.0f 秒 | %.2f m | %.0f 秒 | %.2f m |' % (nm, *o, *l))


if __name__ == '__main__':
    main()
