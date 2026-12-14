"""離線分析：住宅任務實跑中，手臂各部位與底盤到行人（圓柱 r、h）的最近距離。
用法: python3 ped_clearance.py <obstacles_json> <run_no> [<run_no> ...]  （輸出每趟一列＋總表 json）
行人取 result.json walkers.log（每 10 物理步）；機器人取 log.npz 同時刻最近一列（q0..q2 底盤、q3..q8 手臂）。"""
import sys, os, json, math
HERE = os.path.dirname(os.path.abspath(__file__))
EV = os.path.dirname(HERE)
sys.path.insert(0, EV); sys.path.insert(0, os.path.join(os.path.dirname(EV), 'src', 'ammr_wholebody_mpc'))
import numpy as np
import door_offline_check_v1 as C
import bottle_s1_geom as G

ARM = ['link2', 'link3', 'link4', 'link5', 'link6', 'link_eef', 'uflite_gripper_link', 'uflite_finger1', 'uflite_finger2']
SUB = 6   # 每個連桿點雲取 1/SUB 點（距離誤差 < 1 cm，省時間）


def pts_world(q, names):
    out = {}
    for n in names:
        T = C.K.fk(q, n)
        P = C.CL[n][::SUB]
        out[n] = (T[:3, :3] @ P.T).T + T[:3, 3]
    return out


def analyse(run, walkers_spec, base_only_z=None):
    d = os.path.join(EV, 'runs', f'm8house_d2_unified_{run}')
    L = np.load(os.path.join(d, 'log.npz'))['L']
    R = json.load(open(os.path.join(d, 'result.json')))
    W = R.get('walkers')
    if not W:
        return None
    names = W['names']; wl = np.array(W['log'])
    spec = {w['name']: w for w in walkers_spec}
    tl = L[:, 0]
    rows = []
    for r in wl[::5]:                     # 0.5 s 間隔
        t = r[0]
        i = int(np.clip(np.searchsorted(tl, t), 0, len(tl) - 1))
        q = L[i, 1:10]
        wxy = r[1:].reshape(-1, 2)
        # 先粗篩：底盤中心 3 m 內才算
        near = [k for k in range(len(names)) if math.hypot(*(wxy[k] - q[:2])) < 3.0]
        if not near:
            continue
        P = pts_world(q, ['base_link'] + ARM)
        for k in near:
            w = spec[names[k]]
            dist = {n: float(G.cyl_dist(P[n], wxy[k][0], wxy[k][1], 0.0, w['height'], w['radius']).min()) for n in P}
            dA = min(dist[n] for n in ARM)
            nA = min(ARM, key=lambda n: dist[n])
            rows.append((t, k, dist['base_link'], dA, nA, float(np.linalg.norm(P['uflite_gripper_link'].mean(0)[:2] - q[:2]))))
    if not rows:
        return dict(run=run, n=0)
    a = np.array([(r[0], r[1], r[2], r[3], r[5]) for r in rows])
    ib, ia = int(a[:, 2].argmin()), int(a[:, 3].argmin())
    closer = a[:, 3] < a[:, 2]
    return dict(run=run, n=len(rows), base_min=float(a[ib, 2]), base_min_t=float(a[ib, 0]),
                arm_min=float(a[ia, 3]), arm_min_t=float(a[ia, 0]), arm_min_link=rows[ia][4], arm_min_walker=names[rows[ia][1]],
                arm_min_base_at_that=float(a[ia, 2]), reach_at_arm_min=float(a[ia, 4]),
                frac_arm_closer=float(closer.mean()),
                n_arm_lt_030=int((a[:, 3] < 0.30).sum()), n_arm_lt_020=int((a[:, 3] < 0.20).sum()),
                n_arm_closer_and_lt_040=int((closer & (a[:, 3] < 0.40)).sum()),
                arm_min_when_closer=float(a[closer, 3].min()) if closer.any() else None)


if __name__ == '__main__':
    spec = json.load(open(sys.argv[1]))['walkers']
    out = []
    for run in sys.argv[2:]:
        r = analyse(int(run), spec)
        out.append(r)
        if r and r.get('n'):
            print(f"{run}: 底盤最近 {r['base_min']:.3f} m @{r['base_min_t']:.0f}s｜手臂最近 {r['arm_min']:.3f} m @{r['arm_min_t']:.0f}s（{r['arm_min_link']}，{r['arm_min_walker']}，當下底盤 {r['arm_min_base_at_that']:.3f}）｜手臂比底盤近 {100*r['frac_arm_closer']:.0f}%｜手臂<0.30 m {r['n_arm_lt_030']} 次", flush=True)
        else:
            print(run, '無行人資料', flush=True)
    json.dump(out, open(os.path.join(HERE, 'ped_clearance_' + os.path.basename(sys.argv[1]).replace('.json', '') + '.json'), 'w'), ensure_ascii=False, indent=1)
