# 產生 gmpc_wb_ramp.py 的修改副本：HOLD_GI_FIRST=1 ⇒ 全身求解裡「只解底盤」的輔助問題先用對偶作用集法（驗過 KKT 才用），沒過才走原本的 OSQP；預設 0＝原行為
# HOLD_LOG=<檔>：記每次輔助求解的時間、迭代數、狀態；HOLD_DUMP=<資料夾>：超過 HOLD_DUMP_MS（預設 10）的那幾次把矩陣存下來。用法 mk_hold.py <輸出檔> [正式檔]
import sys
src = sys.argv[2] if len(sys.argv) > 2 else '/home/howardchen/masterthesis/evaluation/gmpc_wb_ramp.py'
s = open(src, encoding='utf-8').read()
def rep(a, b):
    global s
    assert s.count(a) == 1, (s.count(a), a[:80]); s = s.replace(a, b)
rep("WB_FAST = os.environ.get('WB_FAST', '0') == '1'", "HOLD_GI_FIRST = os.environ.get('HOLD_GI_FIRST', '0') == '1'     # 只解底盤的輔助問題先用對偶作用集法（驗過才用），沒過走原本 OSQP；只影響作用模式外層的 hold 解\nWB_FAST = os.environ.get('WB_FAST', '0') == '1'")
for ind in ('fut_ = _hold_pool().submit(self.solve, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm={\'mode\': \'hold\'}', 'r_hold = self.solve(X_now, X_ref_win, xi_ref_win, xi_prev, obstacles, arm={\'mode\': \'hold\'}'):
    rep(ind, ind.replace("{'mode': 'hold'}", "{'mode': 'hold', 'aux': True}"))
rep("""        if res is None:
            t_os = time.perf_counter()
""", """        aux_ = (not n_arm and arm is not None and arm.get('aux'))
        t_ax = time.perf_counter()
        if aux_ and HOLD_GI_FIRST:
            wh_ = getattr(self, '_gi_ws_hold', None)
            gx, gy, gi = qp_dual_active(P_sp, q_vec, A_total, lb_total, ub_total, max_steps=200, warm=(wh_[1], wh_[2]) if (WB_FAST and wh_ is not None and wh_[0] == A_total.shape) else None)
            if gx is not None:
                if gi.get('act') is not None:
                    self._gi_ws_hold = (A_total.shape, list(gi['act']), list(gi['sgn']))
                res = SimpleNamespace(x=gx, y=gy, info=SimpleNamespace(status='solved'))
        if res is None:
            t_os = time.perf_counter()
""")
rep("""        solve_time = time.perf_counter() - t0

        status = res.info.status
""", """        solve_time = time.perf_counter() - t0
        if aux_ and HOLD_LOG:
            ms_ = (time.perf_counter() - t_ax) * 1e3
            with open(HOLD_LOG, 'a') as f_:
                f_.write('%.2f %s %s %s %s\\n' % (ms_, getattr(res.info, 'iter', 'gi'), str(res.info.status).replace(' ', '_'), A_total.shape[0], A_total.shape[1]))
            if HOLD_DUMP and ms_ > HOLD_DUMP_MS:
                np.savez(os.path.join(HOLD_DUMP, 'h_%d_%.0f.npz' % (os.getpid(), time.time() * 1e3)), P=P_sp.toarray(), q=np.asarray(q_vec, float), A=A_total.toarray(), l=np.asarray(lb_total, float), u=np.asarray(ub_total, float), x=np.asarray(res.x), ms=ms_)

        status = res.info.status
""")
rep("HOLD_GI_FIRST = os", "HOLD_LOG, HOLD_DUMP, HOLD_DUMP_MS = os.environ.get('HOLD_LOG'), os.environ.get('HOLD_DUMP'), float(os.environ.get('HOLD_DUMP_MS', '10'))\nHOLD_GI_FIRST = os")
compile(s, 'gmpc_wb_ramp.py', 'exec'); open(sys.argv[1], 'w', encoding='utf-8').write(s)
