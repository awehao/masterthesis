"""核對 GI 同式快速版（_qp_dual_active_fast）與原函式逐位元相同：對擷取呼叫裡的每個耦合 QP 兩者各解一次比較 x、y、步數。
用法：check_gi.py <擷取資料夾> [--n N]"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__)); EV = os.path.dirname(HERE)
sys.path.insert(0, EV); sys.path.insert(0, os.path.join(os.path.dirname(EV), 'src', 'ammr_wholebody_mpc'))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('dir'); ap.add_argument('--n', type=int, default=None); a = ap.parse_args()
    import numpy as np
    import gmpc_wb_ramp as GW
    from solve_speed import replay as RP
    orig = GW.qp_dual_active
    st = dict(n=0, same_x=0, same_y=0, same_steps=0, both_none=0, ms_orig=[], ms_fast=[], max_dx=0.0)

    def wrap(P, q, A, l, u, **kw):
        GW.WB_FAST = False
        w = time.perf_counter(); x1, y1, i1 = orig(P, q, A, l, u, **kw); t1 = time.perf_counter() - w
        w = time.perf_counter(); x2, y2, i2 = GW._qp_dual_active_fast(P, q, A, l, u, **kw); t2 = time.perf_counter() - w
        st['n'] += 1; st['ms_orig'].append(t1 * 1e3); st['ms_fast'].append(t2 * 1e3)
        if x1 is None and x2 is None:
            st['both_none'] += 1
        elif x1 is not None and x2 is not None:
            st['same_x'] += int(np.array_equal(x1, x2)); st['same_y'] += int(np.array_equal(y1, y2))
            st['max_dx'] = max(st['max_dx'], float(np.abs(x1 - x2).max()))
        st['same_steps'] += int(i1.get('steps') == i2.get('steps') and i1.get('why') == i2.get('why'))
        return x1, y1, i1
    GW.qp_dual_active = wrap
    for r in RP.load(a.dir, a.n):
        RP.run_one(GW, r)
    mo, mf = np.array(st.pop('ms_orig')), np.array(st.pop('ms_fast'))
    st.update(gi_ms_orig=dict(p50=round(float(np.median(mo)), 2), p95=round(float(np.percentile(mo, 95)), 2), max=round(float(mo.max()), 2)),
              gi_ms_fast=dict(p50=round(float(np.median(mf)), 2), p95=round(float(np.percentile(mf, 95)), 2), max=round(float(mf.max()), 2)))
    print(json.dumps(st))


if __name__ == '__main__':
    main()
