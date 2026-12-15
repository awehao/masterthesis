"""GI 暖啟動核對：對擷取的耦合 QP，冷解一次得作用集；再用 (a) 自身作用集 (b) 擾動作用集（剔 30%、加 10 個隨機列） (c) 前一筆同形狀 QP 的作用集 暖解，比 x 差與步數。"""
import os, sys, time, json
sys.path[:0] = ['/home/howardchen/masterthesis/evaluation', '/home/howardchen/masterthesis/src/ammr_wholebody_mpc']
os.environ['WB_FAST'] = '1'; os.environ['GI_WARM'] = '1'
import numpy as np
import gmpc_wb_ramp as GW

from solve_speed import replay as RP
orig = GW.qp_dual_active
rng = np.random.default_rng(0)
st = dict(n=0, cold_none=0, rows=[])
prev = {}
def wrap(P, q, A, l, u, **kw):
    kw.pop('warm', None)
    w = time.perf_counter(); x0, y0, i0 = orig(P, q, A, l, u, **kw); tc = (time.perf_counter() - w) * 1e3
    st['n'] += 1
    if x0 is None:
        st['cold_none'] += 1; return x0, y0, i0
    act, sgn = i0['act'], i0['sgn']
    m = A.shape[0]
    keep = [j for j in range(len(act)) if rng.random() > 0.3]
    extra = rng.choice(m, size=min(10, m), replace=False)
    cases = dict(self=(act, sgn), pert=([act[j] for j in keep] + list(extra), [sgn[j] for j in keep] + list(rng.choice([-1.0, 1.0], size=len(extra)))))
    if A.shape in prev:
        cases['prevqp'] = prev[A.shape]
    prev[A.shape] = (act, sgn)
    r = dict(shape=list(A.shape), cold_steps=i0['steps'], cold_ms=round(tc, 2), n_act=len(act))
    for k_, w_ in cases.items():
        w = time.perf_counter(); x1, y1, i1 = orig(P, q, A, l, u, warm=w_, **kw); tw = (time.perf_counter() - w) * 1e3
        r[k_] = dict(ok=x1 is not None, steps=i1.get('steps'), ms=round(tw, 2), n_warm=i1.get('n_warm'), why=i1.get('warm_why') or i1.get('why'),
                     dx=None if x1 is None else float(np.abs(x1 - x0).max()), xs=float(np.abs(x0).max()))
    st['rows'].append(r)
    return x0, y0, i0
GW.qp_dual_active = wrap
for rr in RP.load(sys.argv[1], None):
    RP.run_one(GW, rr)
R = st.pop("rows"); json.dump(R, open(os.environ.get('OUT', '/dev/null'), 'w'))
print(json.dumps(st))
for k_ in ('self', 'pert', 'prevqp'):
    xs = [r[k_] for r in R if k_ in r]
    if not xs: continue
    ok = [x for x in xs if x['ok']]
    print(k_, 'n', len(xs), 'ok', len(ok), 'warm_used', sum(1 for x in xs if x['n_warm']), 'max_dx', max([x['dx'] for x in ok] or [0]),
          'steps cold/warm p50 max', np.median([r['cold_steps'] for r in R if k_ in r]), max(r['cold_steps'] for r in R if k_ in r), np.median([x['steps'] for x in ok]), max([x['steps'] for x in ok] or [0]),
          'ms cold/warm p95', round(float(np.percentile([r['cold_ms'] for r in R if k_ in r], 95)), 2), round(float(np.percentile([x['ms'] for x in ok], 95)), 2),
          'fail', [x['why'] for x in xs if not x['ok']][:5], 'warm_why', sorted(set(str(x['why']) for x in xs))[:6])
