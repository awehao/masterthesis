# make the test copy from the installed file
src='/home/howardchen/masterthesis/evaluation/door_pick_ctrl.py'; p='/tmp/claude-1000/s/234175212920/scratchpad/lead/door_pick_ctrl.py'; s=open(src,encoding='utf-8').read()
def rep(a,b,n=1,first=False):
    global s
    c=s.count(a); assert c==n or (first and c>=1),(c,a[:80]); s=s.replace(a,b,1)
rep("""JB_QD = float(os.environ.get('PICK_JB_QD', '0.65'))
""","""JB_QD = float(os.environ.get('PICK_JB_QD', '0.65'))
REACH_LEAD = float(os.environ.get('PICK_REACH_LEAD', '0'))             # 12/26 晚：手的目標最多領先車身多遠（m；0＝關＝原行為）。原本車離站位還有 0.45 m，手的目標就已經是圓柱前面那一點 ⇒ 手伸不到，全身一起算時最便宜的辦法是把車身轉過去湊（車頭離導引最多 45°、再轉回來，手臂跟著大動）
LEAD_V = float(os.environ.get('PICK_LEAD_V', '0.2'))                   #   到站（離站位 FLOW_D1 內）後上限每秒放寬這麼多（m/s）：車子停在站位外一點點時手照樣伸得到
QTH_K = float(os.environ.get('PICK_QTH', '1'))                         #   試驗：伸手期間車頭追蹤權重的倍率
""")
rep("""            if beta >= 1.0 - 1e-12:
                return Tl
            Tj = K.fk(np.r_[float(Xk[0]), float(Xk[1]), float(Xk[2]), q_ref], 'link_tcp')
            gam = XE.minjerk(min(max((beta - JB_G0) / max(1.0 - JB_G0, 1e-6), 0.0), 1.0))[0]
            if gam <= 1e-12:
                return Tj
            T = np.eye(4)
            T[:3, 3] = (1 - gam) * Tj[:3, 3] + gam * Tl[:3, 3]
""","""            ld_ = self._lead(t_abs)
            if beta >= 1.0 - 1e-12 and ld_ is None:
                return Tl
            Tj = K.fk(np.r_[float(Xk[0]), float(Xk[1]), float(Xk[2]), q_ref], 'link_tcp')
            gam = XE.minjerk(min(max((beta - JB_G0) / max(1.0 - JB_G0, 1e-6), 0.0), 1.0))[0]
            if gam <= 1e-12:
                return Tj
            T = np.eye(4)
            T[:3, 3] = (1 - gam) * Tj[:3, 3] + gam * Tl[:3, 3]
            if ld_ is not None:                                         # 領先量超過上限的部分收掉（一半以內完全照原本，之後平順趨近上限）
                dp_ = T[:3, 3] - Tj[:3, 3]; n_ = float(np.linalg.norm(dp_)); a_ = 0.5 * ld_
                if n_ > a_:
                    T[:3, 3] = Tj[:3, 3] + dp_ * ((a_ + (ld_ - a_) * (1.0 - math.exp(-(n_ - a_) / (ld_ - a_)))) / n_)
""")
rep("""    def _motm_t_arm(self, q):
""","""    def _lead(self, t_abs):
        \"\"\"手的目標最多領先車身多遠（m）；None＝不限（關、不是照導航夾圓柱、已開始往前滑）。\"\"\"
        if REACH_LEAD <= 0.0 or type(self) is not TablePickCtrl or not getattr(self, 'flow', None) or getattr(self, '_t_line0', None) is not None:
            return None
        ta_ = getattr(self, '_t_arr', None)
        return REACH_LEAD + (0.0 if ta_ is None else LEAD_V * max(float(t_abs) - float(ta_), 0.0))

    def _motm_t_arm(self, q):
""")
i=s.index("    def _solve(self, q):"); h,t=s[:i],s[i:]
a="""        w0 = time.perf_counter()
        P.park_cap_apply(mpc, self._park_cap())
        try:
            r = mpc.solve(X_now=XO.from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs)
        finally:
            mpc.cfg.u_min, mpc.cfg.u_max = u_min_saved, u_max_saved
"""
assert t.count(a)>=1
t=t.replace(a,"""        w0 = time.perf_counter()
        P.park_cap_apply(mpc, self._park_cap())
        Q0_, Qf0_ = mpc.cfg.Q, mpc.cfg.Qf
        if QTH_K != 1.0 and self.flow and self.phase == 'APPROACH':
            mpc.cfg.Q, mpc.cfg.Qf = np.array(Q0_, float), np.array(Qf0_, float); mpc.cfg.Q[2, 2] *= QTH_K; mpc.cfg.Qf[2, 2] *= QTH_K
        try:
            r = mpc.solve(X_now=XO.from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs)
        finally:
            mpc.cfg.u_min, mpc.cfg.u_max = u_min_saved, u_max_saved
            mpc.cfg.Q, mpc.cfg.Qf = Q0_, Qf0_
""",1)
s=h+t; open(p,'w',encoding='utf-8').write(s); compile(s,p,'exec'); print('ok',s.count('QTH_K'),s.count('_lead('))
# diagnosis: PICK_DIAG=<file> — same step solved again with one thing removed at a time (does not change what is executed)
s=open(p,encoding='utf-8').read()
a="""            r = mpc.solve(X_now=XO.from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs)
        finally:
            mpc.cfg.u_min, mpc.cfg.u_max = u_min_saved, u_max_saved
            mpc.cfg.Q, mpc.cfg.Qf = Q0_, Qf0_
"""
assert s.count(a)==1
s=s.replace(a,"""            r = mpc.solve(X_now=XO.from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs)
            if os.environ.get('PICK_DIAG') and self.phase == 'APPROACH' and arm.get('mode') == 'active':
                sv_ = lambda **kw: np.asarray(mpc.solve(**dict(dict(X_now=XO.from_xytheta(*qp[:3]), X_ref_win=np.array(X), xi_ref_win=np.array(xi), xi_prev=self.u_prev[:3], arm=arm, obstacles=obs), **kw)).u_opt, float)   # noqa: E731
                Tn_ = K.fk(np.asarray(qp, float), 'link_tcp'); Ta_ = np.asarray(arm['T_seq'])
                h_ = lambda T: [float(T[0, 2]), float(T[1, 2]), math.atan2(float(T[1, 0]), float(T[0, 0]))]   # noqa: E731
                d_ = dict(t=float(self.t), qp=[float(x) for x in qp], X0=h_(X[0]), X5=h_(X[5]), XN=h_(X[-1]), lock=getattr(self, '_yaw_lock', None), yref=float(getattr(self, '_yref', 0.0) or 0.0), fw=float(getattr(self, '_flow_w', 0.0)), bp=float(getattr(self, '_bp', 0.0)), wp=float(arm['w_p']), wq=float(arm.get('w_q', 0.0) or 0.0),
                          tcp=[float(x) for x in Tn_[:3, 3]], T0=[float(x) for x in Ta_[0][:3, 3]], TN=[float(x) for x in Ta_[-1][:3, 3]], u=[float(x) for x in r.u_opt], up=[float(x) for x in self.u_prev],
                          q_post0=None if arm.get('q_post') is None else [float(x) for x in arm['q_post'][0]], umax=[float(x) for x in mpc.cfg.u_max], src=src, cbf=int(r.cbf_active))
                w_ = {k_: v_ for k_, v_ in arm.items() if k_ not in ('q_post', 'w_q')}
                d_['no_hand'] = [float(x) for x in sv_(arm=dict(arm, w_p=0.0, w_r=0.0))[:3]]; d_['no_rot'] = [float(x) for x in sv_(arm=dict(arm, w_r=0.0))[:3]]; d_['no_post'] = [float(x) for x in sv_(arm=w_)[:3]]; d_['no_obs'] = [float(x) for x in sv_(obstacles=[])[:3]]
                with open(os.environ['PICK_DIAG'], 'a') as fh_:
                    fh_.write(json.dumps(d_) + chr(10))
        finally:
            mpc.cfg.u_min, mpc.cfg.u_max = u_min_saved, u_max_saved
            mpc.cfg.Q, mpc.cfg.Qf = Q0_, Qf0_
""")
if '\nimport json' not in s: s=s.replace('\nimport os\n','\nimport json\nimport os\n',1)
open(p,'w',encoding='utf-8').write(s); compile(s,p,'exec'); print('diag ok','\nimport json' in s)
# reference that moves only as fast as the car can follow: PICK_REF_LAG=<m>
s=open(p,encoding='utf-8').read()
def rep2(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a[:80]); s=s.replace(a,b)
rep2("""QTH_K = float(os.environ.get('PICK_QTH', '1'))""","""REF_LAG = float(os.environ.get('PICK_REF_LAG', '0'))                   # 12/26 晚：夾圓柱時底盤參考自己以「車子跟得上的速度」走向導航路徑，領先車子最多這麼多（m；0＝關＝原行為）。原本側向拉近 b0 時參考一下跑到車子前方 0.3–0.5 m，車速上限只有 0.12–0.19 ⇒ 追不上，最佳化就轉車頭去搶速度（車頭離導引最多 45°、再轉回來）
REF_KV = float(os.environ.get('PICK_REF_KV', '0.95'))                   #   參考速度＝這個方向上速度框允許的最大值 × 此值（框是車身兩軸各自的上限、輪子也是各管一軸 ⇒ 斜著走可以比較快）
REF_VTOP = float(os.environ.get('PICK_REF_VTOP', '0.30'))               #   參考速率上限（m/s）：只有側向拉近、要追上時才會超過導航名目 0.26
QTH_K = float(os.environ.get('PICK_QTH', '1'))""")
rep2("""def xi_from_X(X, dt):
""","""def _v_dir(d, yaw, box):
    \"\"\"車頭 yaw、往 d 方向走時速度框（車身兩軸各 ≤box）允許的最大速率。\"\"\"
    n = float(np.hypot(*d))
    if n < 1e-9:
        return box
    c, s = math.cos(yaw), math.sin(yaw); x, y = abs(c * d[0] + s * d[1]) / n, abs(-s * d[0] + c * d[1]) / n
    return min(box / max(x, y), max(REF_VTOP, box))


def ref_follow(st, X, q, t, box, dt, lag):
    \"\"\"底盤參考有自己的位置：每拍以 ≤REF_KV·v_dir 走向導航視窗的同一拍，追上之後就是原視窗；離車子 q 超過 lag ⇒ 拉回 lag。偏航不動。
    st＝上一拍的狀態（dict t、p）或 None。回 (視窗, 新狀態, 原視窗第一點離車子多遠)。\"\"\"
    P_ = np.array([[float(Xk[0, 2]), float(Xk[1, 2])] for Xk in X]); p = np.asarray(q, float)[:2]; yw = float(q[2])

    def go(c, tgt, h):
        d = tgt - c; m = float(np.hypot(*d)); return tgt.copy() if m <= 1e-9 else c + d * min(1.0, REF_KV * _v_dir(d, yw, box) * h / m)
    if st is not None and abs(t - st['t']) < 1e-9:
        c = st['p'].copy()                                            # 同一拍重複求解
    else:
        c = go(st['p'], P_[0], t - st['t']) if st is not None and t - st['t'] <= 0.3 else p + 0.0
        if st is None or t - st['t'] > 0.3:                             # 剛開始：從車子現在的位置出發，本來就在 lag 內就直接用原視窗
            e0 = P_[0] - p; c = P_[0].copy() if float(np.hypot(*e0)) <= lag else p + e0 * (lag / float(np.hypot(*e0)))
        e = c - p; n = float(np.hypot(*e))
        if n > lag:
            c = p + e * (lag / n)
    st = dict(t=t, p=c.copy()); h_ = lambda T: math.atan2(float(T[1, 0]), float(T[0, 0]))   # noqa: E731
    out = [XO.from_xytheta(float(c[0]), float(c[1]), h_(X[0]))]
    for k in range(1, len(X)):
        c = go(c, P_[k], dt); out.append(XO.from_xytheta(float(c[0]), float(c[1]), h_(X[k])))
    return out, st, float(np.hypot(*(P_[0] - p)))


def xi_from_X(X, dt):
""")
rep2("""        if P.REF_VCAP and src in ('nav', 'base_goal'):                   # 參考先時間縮放到限速內""","""        lag_ = REF_LAG > 0.0 and self.flow and src == 'nav' and type(self) is TablePickCtrl and self.phase in ('APPROACH', 'CLOSE', 'CONFIRM', 'LIFT', 'VERIFY')
        if lag_:
            vl_ = self._ref_vcap(qp, X)
            X, self._rf_st, ahead_ = ref_follow(getattr(self, '_rf_st', None), list(X), qp, float(self.t), P.CAP_TOP if vl_ is None else vl_, DT, REF_LAG)
            xi = xi_from_X(X, DT)
            if ahead_ > 0.10 and self.t - getattr(self, '_lag_ev_t', -9.0) > 1.0:
                self._lag_ev_t = self.t; self._ev('ref_lag', phase=self.phase, ahead_m=round(ahead_, 3))
        if P.REF_VCAP and src in ('nav', 'base_goal'):                   # 參考先時間縮放到限速內""")
rep2("""            db0_, yg_ = P.YREF_DB, getattr(self, '_turn_yaw', None)""","""            yrs0_ = P.YREF_RESET
            if lag_:
                P.YREF_RESET = 9.0                                    # 這一段車頭本來就會依距離離開鎖定角度（最多 70°）⇒ 不能因為「離實際車頭太遠」重設（重設當拍導引跳 20°）
            db0_, yg_ = P.YREF_DB, getattr(self, '_turn_yaw', None)""")
rep2("""                X, sc_ = P.ref_speed_cap(list(X), None if vr_ is None else P.REF_VCAP_K * vr_, DT, P.REF_WCAP, yaw0=P.yaw_ref_state(self, qp, X, P.REF_WCAP, DT))
            finally:
                P.YREF_DB = db0_
""","""                X, sc_ = P.ref_speed_cap(list(X), None if (vr_ is None or lag_) else P.REF_VCAP_K * vr_, DT, P.REF_WCAP, yaw0=P.yaw_ref_state(self, qp, X, P.REF_WCAP, DT))
            finally:
                P.YREF_DB, P.YREF_RESET = db0_, yrs0_
""")
open(p,'w',encoding='utf-8').write(s); compile(s,p,'exec'); print('follow ok')
