"""離線重播擷取的全身求解呼叫（solve_speed/capture.py 產生）：量時間、核對與當時回傳相同。

用法：replay.py <擷取資料夾> [--n 200] [--reps 3] [--env KEY=VAL ...]
  --env 在匯入求解核心前設定環境變數（例如 WB_FAST=1），用來比較加速開關前後。
輸出 JSON：每筆的重播牆鐘（取 reps 次最小值）、與擷取時回傳的最大差（u_opt、u_arm_seq）、狀態是否一致。
"""
import argparse
import glob
import json
import os
import pickle
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__)); EV = os.path.dirname(HERE)
sys.path.insert(0, EV); sys.path.insert(0, os.path.join(os.path.dirname(EV), 'src', 'ammr_wholebody_mpc'))


def load(d, n=None):
    fs = sorted(glob.glob(os.path.join(d, 'c*.pkl')))
    if n:
        fs = fs[:n]
    K = pickle.load(open(os.path.join(d, 'K.pkl'), 'rb'))
    out = []
    for f in fs:
        r = pickle.load(open(f, 'rb'))
        r['arm']['K'] = K
        r['file'] = os.path.basename(f)
        out.append(r)
    return out


def run_one(GW, r):
    mpc = GW.GMPC(r['cfg'])
    arm = dict(r['arm'])
    arm.pop('t_deadline', None)                                    # 期限是當時的牆鐘時刻，重播不適用
    return mpc.solve(r['X_now'], r['X_ref_win'], r['xi_ref_win'], r['xi_prev'], r['obstacles'], arm, **r['kw'])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--n', type=int, default=None)
    ap.add_argument('--reps', type=int, default=3)
    ap.add_argument('--env', nargs='*', default=[])
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    for kv in a.env:
        k, v = kv.split('=', 1)
        os.environ[k] = v
    import numpy as np
    import gmpc_wb_ramp as GW
    recs = load(a.dir, a.n)
    rows = []
    for r in recs:
        best, res = float('inf'), None
        for _ in range(a.reps):
            w = time.perf_counter()
            res = run_one(GW, r)
            best = min(best, (time.perf_counter() - w) * 1e3)
        o = r['out']
        du = float(np.abs(np.asarray(res.u_opt, float) - np.asarray(o['u_opt'], float)).max()) if o.get('u_opt') is not None else None
        da = (float(np.abs(np.asarray(res.u_arm_seq, float) - np.asarray(o['u_arm_seq'], float)).max())
              if (o.get('u_arm_seq') is not None and res.u_arm_seq is not None) else None)
        ck = res.arm_check or {}
        rows.append(dict(f=r['file'], cls=r['ctx'].get('cls'), phase=r['ctx'].get('phase'), ms_live=round(r['ms'], 2), ms=round(best, 2),
                         du=du, da=da, st_same=str(res.status) == o['status'], fb_same=ck.get('fallback') == o.get('fallback'), fb=ck.get('fallback')))
    ms = np.array([x['ms'] for x in rows])
    summ = dict(n=len(rows), ms_p50=round(float(np.median(ms)), 2), ms_p95=round(float(np.percentile(ms, 95)), 2), ms_max=round(float(ms.max()), 2),
                du_max=max((x['du'] or 0.0) for x in rows), da_max=max((x['da'] or 0.0) for x in rows),
                st_diff=sum(1 for x in rows if not x['st_same']), fb_diff=sum(1 for x in rows if not x['fb_same']), env=a.env)
    print(json.dumps(summ, ensure_ascii=False))
    if a.out:
        json.dump(dict(summary=summ, rows=rows), open(a.out, 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
