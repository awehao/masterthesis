"""已有的 Isaac 紀錄（擁擠的家、移動中夾取）：去夾圓柱的途經點離真正的箱子多近、繞了多遠；換成「選好當下的位置→站位，用看過的箱子全部的面」會變怎樣。
用法：專案根目錄，OMP_NUM_THREADS=1 python3 途經點離箱子多近.py [幾趟；空＝全部]"""
import glob, json, math, os, sys, time
from multiprocessing import Pool
os.environ.update(M8_SCENE_REG='20261230_m8_house_hard2_scene.json', PICK_PATH='1', PICK_FLOW='1', CYL_SIDE='west')
sys.path[:0] = ['evaluation', 'evaluation/motm_b', 'src/ammr_wholebody_mpc']
import numpy as np
def dbox(p):
    return min(math.hypot(max(abs(p[0] - c[0]) - 0.2, 0), max(abs(p[1] - c[1]) - 0.2, 0)) for c in C)


C = [[0.95, 3.0], [0.95, 5.4]]                                       # 茶几西邊兩個 0.4 m 方箱的中心（情境檔 unknown_c1、c2）


def plen(P): return float(sum(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(P, P[1:])))


def one(a):
    import cyl_reach_map as CR
    src, g, seed, run = a; p = 'evaluation/runs/m8house_d2_unified_%s/' % run
    try:
        gl = [json.loads(l[l.index('{'):]) for l in open(p + 'sup.log') if '{' in l and ('"pick_goal"' in l or '"pick_estimate"' in l)]
        e = next(x for x in gl if x['what'] == 'pick_goal' and x.get('side')); es = [x for x in gl if x['what'] == 'pick_estimate'][0]
        S = np.load(p + 'scans.npz', allow_pickle=True)['S']
    except Exception as ex: return dict(run=run, err=repr(ex)[:80])   # noqa: BLE001
    b0 = np.array(e['base'][:2]); pc = np.array(e['via'][-1]); u = pc - b0; u = u / np.hypot(*u); t1 = e['t']; ts = S[:, 0]
    i1 = max(int(np.searchsorted(ts, t1)) - 1, 0); q1 = S[i1, 1:4]
    def pts(row, rmax=4.0):
        r = row[4:]; k = np.nonzero(np.isfinite(r) & (r < rmax))[0]; th = row[3] + AMIN + k * AINC
        return np.c_[row[1] + r[k] * np.cos(th), row[2] + r[k] * np.sin(th)]
    # 跟線上同一份算法（cyl_reach_map.persist_pts、route_now）：最近 15 秒、每 0.3 秒一筆、轉彎快的不收
    H, last = [], -9.0
    for i in range(max(int(np.searchsorted(ts, t1 - 15)), 1), i1 + 1):
        dy = abs((S[i, 3] - S[i - 1, 3] + math.pi) % (2 * math.pi) - math.pi)
        if dy <= 0.25 * max(ts[i] - ts[i - 1], 0.02) and ts[i] - last >= 0.3: H.append((ts[i], pts(S[i]))); last = ts[i]
    old = e['via'][:-1]; w0 = time.perf_counter(); v, inf = CR.route_now(CR.persist_pts(H), q1[:2], b0, old); ms = (time.perf_counter() - w0) * 1e3
    return dict(src=src, g=g, seed=seed, run=run, q1=q1[:2].round(2).tolist(), b0=b0.round(2).tolist(), old=[[round(a_, 2) for a_ in x] for x in old], dold=round(min([dbox(x) for x in old] or [9]), 2), inf=inf, new=v, dnew=None if not v else round(min(dbox(x) for x in v), 2), ms=round(ms))


AMIN, AINC = -3.14159, 2 * 3.14159 / 359
if __name__ == '__main__':
    J, seen = [], set()
    for f in sorted(glob.glob('後續研究/F_拉開差距的任務/**/isaac.jsonl', recursive=True)):
        for l in open(f):
            r = json.loads(l)
            if r['group'] in ('NM', 'NH') and r['run'] not in seen and r.get('lay', 'A') == 'A' and ('任務甲' in f or '行人時間' in f or '四種做法' in f): seen.add(r['run']); J.append((f.split('/')[2] + '/' + f.split('/')[3], r['group'], r['seed'], r['run']))
    if len(sys.argv) > 1: J = J[-int(sys.argv[1]):]
    with Pool(8) as pool: X = [x for x in pool.map(one, J, chunksize=4) if x]
    E = [x for x in X if 'err' in x]; X = [x for x in X if 'err' not in x]; json.dump(X, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '途經點離箱子多近.json'), 'w'), ensure_ascii=False)
    N = [x for x in X if x['new'] is not None]; print('趟數', len(X), '讀不到', len(E), '｜有途經點（不含站位前方那點）', sum(bool(x['old']) for x in X), '｜會換掉', len(N))
    f = lambda Q, k, v: sum(x[k] is not None and x[k] < v for x in Q)      # noqa: E731
    print('途經點離真正的箱子 <0.40 m：換之前 %d 趟、換之後 %d 趟；<0.30：%d、%d' % (f(X, 'dold', .4), f(N, 'dnew', .4) + f([x for x in X if x['new'] is None], 'dold', .4), f(X, 'dold', .3), f(N, 'dnew', .3) + f([x for x in X if x['new'] is None], 'dold', .3)))
    print('沒換掉但離箱子 <0.40：', [(x['run'], x['dold'], x['inf']) for x in X if x['new'] is None and x['dold'] < .4]); print('算一次 ms 最大', max(x['ms'] for x in X))
    for x in N: print(x)
