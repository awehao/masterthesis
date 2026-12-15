"""後續研究（12/14 Howard：先解決求解過長）：擷取住宅任務全身求解呼叫，供離線重播量時間與核對加速前後解相同。

SOLVE_CAPTURE=<資料夾> 時由控制工作程序安裝（world_d2_node.py）；未設＝不匯入、行為與原本相同。
  1. 全身求解（gmpc_wb_ramp.GMPC.solve）：每次外層手臂作用呼叫記一行 jsonl（牆鐘、hold 子呼叫、耦合子呼叫、組裝／GI／OSQP 分項、呼叫端類別與階段）。
     牆鐘 ≥ SOLVE_CAPTURE_MS（預設 35 ms）的每一次，加上每 SOLVE_CAPTURE_EVERY（預設 20）次取一次，另存 pickle（輸入＋回傳）供離線重播；上限 SOLVE_CAPTURE_MAX（預設 1500）。
  2. 停止掃掠淨空（door_pass_ctrl.DoorPassCtrl._sweep_pooled）：每次記取樣數與牆鐘。
擷取本身（寫檔）佔用同一控制拍：只用於剖析趟，不用於比較趟。
"""
import json
import os
import pickle
import sys
import time

DIR = os.environ.get('SOLVE_CAPTURE')
MS = float(os.environ.get('SOLVE_CAPTURE_MS', '35'))
EVERY = int(os.environ.get('SOLVE_CAPTURE_EVERY', '20'))
MAX = int(os.environ.get('SOLVE_CAPTURE_MAX', '1500'))
ST = dict(calls=0, saved=0, k_saved=False)
_STACK = []
_LOG = None


def _w(rec):
    global _LOG
    if _LOG is None:
        _LOG = open(os.path.join(DIR, 'calls_%d.jsonl' % os.getpid()), 'a', buffering=1)
    _LOG.write(json.dumps(rec, default=str) + '\n')


def _ctx():
    f = sys._getframe(2)
    for _ in range(8):
        s = f.f_locals.get('self')
        if s is not None and not type(s).__name__.startswith('GMPC'):
            t_ = getattr(s, 't', None)
            return dict(cls=type(s).__name__, phase=getattr(s, 'phase', None), t=None if t_ is None else float(t_))
        f = f.f_back
        if f is None:
            break
    return dict(cls=None, phase=None, t=None)


def install():
    import gmpc_wb_ramp as GW
    if getattr(GW.GMPC.solve, '_capture', False):
        return
    os.makedirs(DIR, exist_ok=True)
    orig = GW.GMPC.solve

    def solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=None, arm=None, **kw):
        outer = arm is not None and arm.get('mode') == 'active' and not arm.get('_inner')
        if not outer:
            w = time.perf_counter()
            r = orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, **kw)
            if _STACK:
                key = 'inner_ms' if (arm is not None and arm.get('_inner')) else 'hold_ms'
                _STACK[-1][key] = _STACK[-1].get(key, 0.0) + (time.perf_counter() - w) * 1e3
            return r
        _STACK.append({})
        w = time.perf_counter()
        try:
            r = orig(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm, **kw)
        finally:
            sub = _STACK.pop()
        ms = (time.perf_counter() - w) * 1e3
        ST['calls'] += 1
        ck = r.arm_check or {}
        qp = {k_: v_ for k_, v_ in (ck.get('qp') or {}).items() if k_ not in ('dump', 'slow_dump')}
        ctx = _ctx()
        _w(dict(c=ST['calls'], ms=round(ms, 3), hold=round(sub.get('hold_ms', 0.0), 3), inner=round(sub.get('inner_ms', 0.0), 3),
                asm=qp.get('asm_ms'), gi=qp.get('gi_ms'), osqp=qp.get('osqp_ms'), solver=qp.get('solver'), gi_steps=qp.get('gi_steps'), gi_warm=qp.get('gi_warm'),
                fb=ck.get('fallback'), n_obs=len(obstacles or []), **ctx))
        if ST['saved'] < MAX and (ms >= MS or ST['calls'] % EVERY == 0):
            try:
                if not ST['k_saved']:
                    with open(os.path.join(DIR, 'K.pkl'), 'wb') as f_:
                        pickle.dump(arm['K'], f_)
                    ST['k_saved'] = True
                a_ = {k: v for k, v in arm.items() if k != 'K' and not callable(v)}
                rec = dict(cfg=self.cfg, X_now=X_now, X_ref_win=X_ref_win, xi_ref_win=xi_ref_win, xi_prev=xi_prev, obstacles=obstacles, arm=a_, kw=kw,
                           ctx=ctx, ms=ms, sub=sub, call=ST['calls'],
                           out=dict(status=str(r.status), u_opt=getattr(r, 'u_opt', None), u_arm_seq=getattr(r, 'u_arm_seq', None), fallback=ck.get('fallback'), qp=qp))
                with open(os.path.join(DIR, 'c%06d.pkl' % ST['calls']), 'wb') as f_:
                    pickle.dump(rec, f_, protocol=pickle.HIGHEST_PROTOCOL)
                ST['saved'] += 1
            except Exception as e_:                               # noqa: BLE001
                if ST.get('err') is None:
                    ST['err'] = repr(e_)[:300]
                    print('[solve_capture] error ' + ST['err'], flush=True)
        return r

    solve._capture = True
    GW.GMPC.solve = solve
    try:
        import door_pass_ctrl as DP
        orig_sw = DP.DoorPassCtrl._sweep_pooled

        def _sweep_pooled(self, Qs):
            w = time.perf_counter()
            r = orig_sw(self, Qs)
            _w(dict(sweep=len(Qs), ms=round((time.perf_counter() - w) * 1e3, 3), cls=type(self).__name__, phase=getattr(self, 'phase', None), t=float(getattr(self, 't', 0.0))))
            return r
        DP.DoorPassCtrl._sweep_pooled = _sweep_pooled
    except Exception as e_:                                       # noqa: BLE001
        print('[solve_capture] sweep wrap failed ' + repr(e_)[:200], flush=True)
    print('[solve_capture] installed dir=%s ms>=%.0f every=%d max=%d' % (DIR, MS, EVERY, MAX), flush=True)
