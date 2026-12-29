#!/usr/bin/env python3
"""強化學習對手的訓練資料：從成功趟的 100 Hz 紀錄切出「手要動」的段落，存成 20 Hz 的夾爪軌跡、底盤軌跡、手臂角度。
只當「手要去哪裡」的題目（底盤怎麼走由對手自己學）；底盤軌跡只用來定站位。
段落：抓門把、開門、夾圓柱、抓抽屜把手、拉抽屜、夾筆、推抽屜、回程抓門把、關門。
情況分兩份：訓練用 26 種（練習用過的），考試的 40 種不拿來訓練。
用法：切軌跡.py <輸出.npz> <isaac.jsonl> [更多 isaac.jsonl]"""
import json, os, sys
import numpy as np
M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'src/ammr_wholebody_mpc', M + 'evaluation']
from ammr_wholebody_mpc.wholebody_kinematics import WholeBodyKinematics
K = WholeBodyKinematics.from_urdf_file(M + 'evaluation/models/omni_bot_wholebody_expanded.urdf')
DEC = 5                                                     # 100 Hz → 20 Hz


def segs(ev):
    """回傳 [(段名, 起, 迄)]；時間為世界時間。"""
    out = []; t = {}
    phase = [(e['t'], e.get('phase'), e.get('task')) for e in ev if e['what'] in ('pick_phase', 'pick_start')]
    one = lambda w: [e['t'] for e in ev if e['what'] == w]
    if one('app_start') and one('bind_committed'): out.append(('抓門把', one('app_start')[0], one('bind_committed')[0]))
    if one('bind_committed') and one('release_committed'): out.append(('開門', one('bind_committed')[0], one('release_committed')[0]))
    st = [e['t'] for e in ev if e['what'] == 'pick_start']; cl = [p[0] for p in phase if p[1] == 'CLOSE']
    nm = ['夾圓柱', '抓抽屜把手', '回程抓門把']
    for k, s in enumerate(st[:3]):
        c = [x for x in cl if x > s]
        if c: out.append((nm[k], s, c[0]))
    P = {}
    for a, p, _ in phase: P.setdefault(p, []).append(a)
    if 'PULL' in P and one('drawer_release_committed'): out.append(('拉抽屜', P['PULL'][0], one('drawer_release_committed')[0]))
    mk = [a for a, p, k in phase if k == 'marker']
    if mk and [x for x in cl if x > mk[0]]: out.append(('夾筆', mk[0], [x for x in cl if x > mk[0]][0]))
    if 'PUSH_OVER' in P and one('pick_dr_closed'): out.append(('推抽屜', P['PUSH_OVER'][0], one('pick_dr_closed')[0]))
    if 'SWING' in P and one('door_release2_committed'): out.append(('關門', P['SWING'][0], one('door_release2_committed')[0]))
    return out


if __name__ == '__main__':
    C = []; names = []; runs = []
    for f in sys.argv[2:]:
        for l in open(f):
            j = json.loads(l)
            if j['group'] != 'NM' or not str(j['verdict']).startswith('OK'): continue
            d = M + 'evaluation/runs/m8house_d2_unified_%d/' % j['run']
            if not os.path.exists(d + 'log.npz'): continue
            L = np.load(d + 'log.npz')['L']; ev = json.load(open(d + 'd2_d2w.json'))['events']
            for nm, a, b in segs(ev):
                i0, i1 = np.searchsorted(L[:, 0], (a, b)); Q = L[i0:i1:DEC, 1:10]
                if len(Q) < 12: continue
                T = np.array([K.fk(q, 'link_tcp') for q in Q])
                C.append((Q.astype(np.float32), T[:, :3, :].astype(np.float32))); names.append(nm); runs.append(j['run'])
    n = np.array([len(c[0]) for c in C]); Q = np.concatenate([c[0] for c in C]); T = np.concatenate([c[1] for c in C])
    np.savez_compressed(sys.argv[1], Q=Q, T=T, n=n, off=np.r_[0, n.cumsum()[:-1]], name=np.array(names), run=np.array(runs))
    print('趟數', len(set(runs)), '段數', len(C), '總拍數', n.sum())
    for k in dict.fromkeys(names): m = np.array(names) == k; print('  %s：%d 段，長度中位 %.1f s（%.1f–%.1f）' % (k, m.sum(), np.median(n[m]) * .05, n[m].min() * .05, n[m].max() * .05))
