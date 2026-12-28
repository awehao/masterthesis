"""開門求解變慢（12/29）：限制列數／障礙順序變動時，新的暖啟動（GI_WARM_MAP=1）對原本的。
用法：核對.py <gmpc_wb_ramp 所在資料夾> <0|1>  → 每題每種變動印 JSON（步數、毫秒、答案）"""
import copy, json, os, sys, time
M = '/home/howardchen/masterthesis/'
sys.path[:0] = [sys.argv[1], M + 'evaluation', M + 'src/ammr_wholebody_mpc']
os.environ.update(WB_FAST='1', GI_WARM='1', HOLD_GI_FIRST='1', GI_WARM_MAP=sys.argv[2])
import numpy as np
import gmpc_wb_ramp as GW
from solve_speed import replay as RP
assert os.path.dirname(GW.__file__) == os.path.abspath(sys.argv[1]), GW.__file__
orig, log = GW.qp_dual_active, []
def wrap(P, q, A, l, u, **kw):
    w = time.perf_counter(); r = orig(P, q, A, l, u, **kw)
    log.append((A.shape[1] > 100, r[2].get('steps'), (time.perf_counter() - w) * 1e3, r[2].get('n_warm'), A.shape[0], r[0] is not None)); return r
GW.qp_dual_active = wrap
RR = RP.load(M + 'evaluation/runs/solve_capture_t1cap2')[::2]; out = []
def variants(ob):
    yield 'same', ob
    if len(ob) > 1:
        yield 'drop_first', ob[1:]
        yield 'drop_last', ob[:-1]
        yield 'reverse', ob[::-1]
        c = dict(ob[0]); c['x'] = float(c['x']) + 0.5; yield 'add_front', [c] + list(ob)
for r in RR:
    for nm, ob in variants(list(r['obstacles'] or [])):
        mpc = GW.GMPC(r['cfg']); arm = dict(r['arm']); arm.pop('t_deadline', None)
        f = lambda o: mpc.solve(r['X_now'], r['X_ref_win'], r['xi_ref_win'], r['xi_prev'], o, dict(arm), **r['kw'])
        try:
            f(r['obstacles']); log.clear(); w = time.perf_counter(); s = f(ob); t = (time.perf_counter() - w) * 1e3
        except Exception as e:                                        # noqa: BLE001
            out.append(dict(f=r['file'], v=nm, err=repr(e)[:80])); continue
        out.append(dict(f=r['file'], v=nm, nob=len(ob), ms=t, log=[list(x) for x in log], u=np.asarray(s.u_opt, float).tolist(), ua=None if s.u_arm_seq is None else np.asarray(s.u_arm_seq, float).ravel().tolist(), st=str(s.status)))
json.dump(out, open(sys.argv[3], 'w'))
