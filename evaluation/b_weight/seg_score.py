#!/usr/bin/env python3
"""後續研究 B1：茶几段（mission/launch/run_seg.sh）一趟的評分。
用法：python3 seg_score.py TAG [TAG ...] [--append 檔案.jsonl] [--json]
時間都從起點交權（d2_takeover）起算、模擬秒。
  ok      ：世界節點有 seg_end、沒有工程中止、替身沒有中止
  T_seg   ：交權 → 收臂完成（pick_stowed）
  里程碑  ：送取物封包、閉爪、抬起確認、放進收納盒、收臂完成
  平順    ：底盤平移加速度、加加速度 RMS（m/s²、m/s³；實際套用的底盤命令轉世界座標）、偏航加加速度 RMS、手臂關節加加速度 RMS（各關節平方和）——都先做 0.25 s 移動平均
  安全    ：離行人最近距離（中心距−行人半徑，m）、實測淨空最小值（世界節點）、安全鏈不符次數
  即時性  ：控制拍往返 >50 ms 次數、p99
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROOT = os.path.dirname(HERE)
D = os.path.join(HERE, 'results', 'motm_direct', 'd2')


def _walkers(meta_seg):
    """行人路線（同 walkers.walker_pos；速度比例、時間偏移照該趟設定）。"""
    if not meta_seg or meta_seg.get('walkers') != '1':
        return [], 0.0, 1.0
    sc = json.load(open(os.path.join(HERE, 'experiments', meta_seg.get('scene') or '20261121_m8_house_r2w3_scene.json')))
    ob = json.load(open(os.path.join(ROOT, sc['obstacles']['path'])))
    return ob.get('walkers', []), float(meta_seg.get('walker_t0') or 0.0), float(meta_seg.get('walker_speed_scale') or 1.0)


def walker_pos(w, t, scale):
    p0, p1 = np.asarray(w['p0'], float), np.asarray(w['p1'], float)
    L = float(np.linalg.norm(p1 - p0)); v = float(w['speed_mps']) * scale; dw = float(w.get('dwell_s', 0.0))
    T_leg = L / v; T = 2 * (T_leg + dw)
    s = (float(t) + float(w.get('phase_s', 0.0))) % T
    if s < T_leg:
        return p0 + (p1 - p0) * (s / T_leg)
    s -= T_leg
    if s < dw:
        return p1.copy()
    s -= dw
    if s < T_leg:
        return p1 + (p0 - p1) * (s / T_leg)
    return p0.copy()


SMOOTH_K = 25                                                         # 平順指標先做 0.25 s 移動平均（未平滑的三階差分 p95 在同設定重複趟間差 30–60%，0.25 s 平滑後約 10%）


def _ma(x, k):
    c = np.cumsum(np.r_[np.zeros((1,) + x.shape[1:]), x], axis=0)
    return (c[k:] - c[:-k]) / k


def score(tag):
    w = json.load(open(os.path.join(D, tag + '_d2w.json')))
    st = json.load(open(os.path.join(D, tag + '_stub.json')))
    zl = np.load(os.path.join(D, tag + '_d2w.npz'))
    rows = np.load(os.path.join(D, tag + '_stub.npz'))['rows']
    ev = {}
    for e in w['events']:
        k = e['what'] if e['what'] != 'pick_phase' else 'phase:' + str(e.get('phase'))
        ev.setdefault(k, e)
    out = dict(tag=tag, seg=w.get('seg'))
    t0 = ev.get('d2_takeover', {}).get('t')
    why = []
    if 'seg_end' not in ev:
        why.append('no_seg_end')
    if w.get('aborted') is not None:
        why.append('world_abort:' + str(w['aborted'].get('why')))
    if st.get('abort'):
        why.append('stub_abort:' + str(st['abort']))
    out['ok'] = not why
    out['why'] = why
    if t0 is None:
        return out
    rel = lambda k: None if k not in ev else round(float(ev[k]['t']) - t0, 3)   # noqa: E731
    out['t_takeover'] = t0
    out['T_seg'] = rel('seg_end')
    if 'phase:CLOSE' in ev:                                          # 閉爪那一拍的 TCP 對抓取位姿誤差（抓取品質）
        out['close_ep_mm'], out['close_er_deg'] = ev['phase:CLOSE'].get('ep_mm'), ev['phase:CLOSE'].get('er_deg')
    out['mile'] = dict(pick_app=rel('pick_app'), close=rel('phase:CLOSE'), lifted=rel('pick_lifted'), binned=rel('pick_binned'), stowed=rel('pick_stowed'))
    t1 = float(ev['seg_end']['t']) if 'seg_end' in ev else float(rows[-1, 0])
    R = rows[(rows[:, 0] >= t0) & (rows[:, 0] <= t1)]
    if len(R) > 60:
        dt = 0.01                                                     # 替身每物理步一列
        th, tw = R[:, 3], R[:, 11:14]                                 # 實際套用的底盤命令（車身座標）⇒ 世界座標速度
        V = np.c_[np.cos(th) * tw[:, 0] - np.sin(th) * tw[:, 1], np.sin(th) * tw[:, 0] + np.cos(th) * tw[:, 1]]
        Vs, Ws = _ma(V, SMOOTH_K), _ma(tw[:, 2:3], SMOOTH_K)
        qd = _ma(np.diff(R[:, 4:10], axis=0) / dt, SMOOTH_K)
        out['path_m'] = round(float(np.sum(np.linalg.norm(np.diff(R[:, 1:3], axis=0), axis=1))), 3)
        out['acc_base_rms'] = round(float(np.sqrt((np.linalg.norm(np.diff(Vs, axis=0) / dt, axis=1) ** 2).mean())), 4)
        out['jerk_base_rms'] = round(float(np.sqrt((np.linalg.norm(np.diff(Vs, n=2, axis=0) / dt ** 2, axis=1) ** 2).mean())), 3)
        out['jerk_yaw_rms'] = round(float(np.sqrt(((np.diff(Ws, n=2, axis=0) / dt ** 2) ** 2).mean())), 3)
        out['jerk_arm_rms'] = round(float(np.sqrt(((np.diff(qd, n=2, axis=0) / dt ** 2) ** 2).sum(1).mean())), 3)
        out['v_max'] = round(float(np.linalg.norm(V, axis=1).max()), 3)
        Rs = R[::5]
        W, T0, sc = _walkers(w.get('seg'))
        if W:
            dmin, who = 9.0, None
            for wk in W:
                P = np.array([walker_pos(wk, t + T0, sc) for t in Rs[:, 0]])
                d = np.linalg.norm(P - Rs[:, 1:3], axis=1) - float(wk['radius'])
                if float(d.min()) < dmin:
                    dmin, who = float(d.min()), wk['name']
            out['walker_dmin'] = round(dmin, 3)
            out['walker_dmin_who'] = who
    mc = w.get('meas_clear_min') or {}
    out['clear_min'] = {k: round(float(v), 4) for k, v in mc.items()}
    out['chain_warn'] = {k: v.get('n') for k, v in (w.get('lenient_warnings') or {}).items()}
    n_ev = lambda k: sum(1 for e in w['events'] if e['what'] == k)   # noqa: E731
    out['late'] = dict(tail_started=n_ev('tail_started'), recover_ticks=n_ev('late_recover'), recovered=n_ev('late_recovered'),
                       max_run=max([int(e.get('n_late', 0)) for e in w['events'] if e['what'] == 'late_recover'] or [0]))   # 晚到恢復（D2_LATE_RECOVER）：恢復拍數、接回次數、最長連續晚到
    LG = [json.loads(x) for x in zl['log']]
    rt = np.array([r['roundtrip_ms'] for r in LG if r.get('roundtrip_ms') is not None], float)
    if len(rt):
        out['ticks'] = dict(n=int(len(rt)), over50=int((rt > 50).sum()), p99=round(float(np.percentile(rt, 99)), 1), max=round(float(rt.max()), 1))
    out['wall_s'] = w.get('wall_s')
    return out


def main():
    a = sys.argv[1:]
    app = None
    if '--append' in a:
        i = a.index('--append'); app = a[i + 1]; del a[i:i + 2]
    as_json = '--json' in a
    a = [x for x in a if x != '--json']
    for tag in a:
        try:
            r = score(tag)
        except Exception as e:                                        # noqa: BLE001
            r = dict(tag=tag, ok=False, why=['score_error:' + repr(e)[:200]])
        if as_json:
            print(json.dumps(r, ensure_ascii=False))
        else:
            m = r.get('mile') or {}
            print('%-10s ok=%-5s T=%-7s app=%-6s close=%-6s lift=%-6s bin=%-6s ep=%-5s ab=%-6s jb=%-6s jy=%-6s ja=%-7s wd=%-6s >50=%s %s' % (
                tag, r.get('ok'), r.get('T_seg'), m.get('pick_app'), m.get('close'), m.get('lifted'), m.get('binned'), r.get('close_ep_mm'),
                r.get('acc_base_rms'), r.get('jerk_base_rms'), r.get('jerk_yaw_rms'), r.get('jerk_arm_rms'), r.get('walker_dmin'), (r.get('ticks') or {}).get('over50'), ','.join(r.get('why') or [])))
        if app:
            with open(app, 'a') as f:
                f.write(json.dumps(r, ensure_ascii=False) + '\n')


if __name__ == '__main__':
    main()
