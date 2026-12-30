"""四個小修改（都有開關、預設關）。用法：裝.py <根目錄>；每一處都要剛好找到一次才寫。
A LASER_HOLD_CLOSE=2：手指開始合就先停止光達修正（到連接好或 2 s 為止）
B OPEN_KEEP_RETRY=2,5：開門算不出解時，離門扇的安全距離依序多讓 2、5 mm 再算（不走慢的備援）
C 開門算不出解時，把最近 12 拍的障礙物一起存檔；關門時手邊還有會動的障礙物就記一筆（只是記錄）
D OPEN_LEAF_BAND=0.15：開門時，門扇旁這個距離內、或速度跟門扇一致的「會動的障礙物」當成門扇，不去避它（關門段早就這樣做；開門段原本只有 0.06 m）"""
import sys, py_compile
R = sys.argv[1].rstrip('/') + '/'
E = []
E.append(('evaluation/odo_laser.py', "class DoorAngle:", '''HOLD_CLOSE = float(os.environ.get('LASER_HOLD_CLOSE', '0') or 0)          # 12/30：手指開始合就先停止光達修正，到連接好或這麼多秒為止。原本要等連接好才停，合爪 0.8 s 內估計位置會移 1–6 mm（抓門把那次 5.03 mm 超過 5 mm 而停；夾圓柱中位數 3.6 mm）。0＝原行為
_T_CLOSE = [None]


def closing(t, shut, attached):
    """shut＝手指命令是合的；attached＝已經夾住東西。回 True ⇒ 這一步不補修正。"""
    if HOLD_CLOSE <= 0 or not shut:
        _T_CLOSE[0] = None; return False
    if _T_CLOSE[0] is None:
        _T_CLOSE[0] = float(t)
    return not attached and float(t) - _T_CLOSE[0] < HOLD_CLOSE


class DoorAngle:'''))
E.append(('evaluation/isaac_m8_house_d2.py', "                ODO.hold = bool((bound and not released) or dr_bound)   #", "                ODO.hold = bool((bound and not released) or dr_bound) or (_ODL is not None and _ODL.closing(t, fcmd < FINGER_OPEN - 1e-4, bool(cyl_attached)))   #"))
E.append(('evaluation/motm_dry/stub_isaac_d2.py', "LASER.hold = isinstance(self.bind, dict) or self.dr_att is not None;", "LASER.hold = isinstance(self.bind, dict) or self.dr_att is not None or sys.modules['odo_laser'].closing(self.t, self.fcmd_last < 0.0088, self.cyl_att is not None);"))
E.append(('evaluation/gmpc_wb_ramp.py', "GI_WARM = os.environ.get('GI_WARM', '0') == '1' ", "KEEP_RETRY = [float(x_) * 1e-3 for x_ in os.environ.get('OPEN_KEEP_RETRY', '').split(',') if x_]   # 12/30（空＝關）：開門段「底盤離門扇」下界太緊而無解時，依序多讓這幾 mm 再算（存下來的 7 次無解，2 mm 就都有解、每次 1–5 ms）；碰撞核對門檻另外算、不變\nGI_WARM = os.environ.get('GI_WARM', '0') == '1' "))
E.append(('evaluation/gmpc_wb_ramp.py', "                qp_info = dict(solver='gi' if gx is not None else 'osqp', gi_why=gi.get('why'),", '''                keep_rel_ = None
                if gx is None and KEEP_RETRY and gi.get('why') == 'infeasible':
                    kb_ = next(((a_, b_) for nm_, a_, b_ in _rm if nm_ == 'base_door_keepout'), None)
                    for r_ in (KEEP_RETRY if kb_ is not None else []):
                        lk_ = lb_total.copy(); lk_[kb_[0]:kb_[1]] -= r_
                        gx, gy, gi_ = qp_dual_active(P_sp, q_vec, A_total, lk_, ub_total, deadline=arm.get('t_deadline'))
                        if gx is not None:
                            lb_total, gi, keep_rel_ = lk_, gi_, r_; break
                qp_info = dict(solver='gi' if gx is not None else 'osqp', gi_why=gi.get('why'),'''))
E.append(('evaluation/gmpc_wb_ramp.py', "                if gi.get('why') == 'time_budget':\n                    raise QPTimeBudget('gi time_budget", "                if keep_rel_ is not None:\n                    qp_info['keep_relaxed_mm'] = keep_rel_ * 1e3; self.n_keep_relaxed = getattr(self, 'n_keep_relaxed', 0) + 1; print('[gmpc] 開門：離門扇的安全距離多讓 %.0f mm 才有解（第 %d 次）' % (keep_rel_ * 1e3, self.n_keep_relaxed), flush=True)\n                if gi.get('why') == 'time_budget':\n                    raise QPTimeBudget('gi time_budget"))
E.append(('evaluation/door_open_exec_ctrl.py', "            self._obs_last = (self.t, out)\n            return out", "            self._obs_last = (self.t, out); self._obs_ring = (getattr(self, '_obs_ring', None) or [])[-11:] + [(round(float(self.t), 3), [round(float(v_), 3) for v_ in q[:3]], [[round(float(o_[k_]), 3) for k_ in ('x', 'y', 'radius', 'vx', 'vy')] + [bool(o_.get('static', False))] for o_ in out])]   # 最近 12 拍的障礙物（只給算不出解時存檔用）\n            return out"))
E.append(('evaluation/door_open_exec_ctrl.py', "sigma_eff=float(sig_eff), g=float(g), phi_ref=phis)", "sigma_eff=float(sig_eff), g=float(g), phi_ref=phis, obs_recent=getattr(self, '_obs_ring', None))"))
E.append(('evaluation/door_open_exec_ctrl.py', "                out = _G.door_filter(out, ap_, getattr(self, '_phi_meas_last', None))\n", """                out = _G.door_filter(out, ap_, getattr(self, '_phi_meas_last', None))
                if OPEN_LEAF_BAND > 0 and out:                            # 12/30：轉動中的門扇被追蹤器認成移動障礙（中心落後）⇒ CBF 把底盤煞住一拍、下一拍就跟不上門（Isaac 1315）；同關門段 s134d＋_leaf_like
                    out = leaf_drop(out, ap_['door'], getattr(self, '_phi_meas_last', None), -float(self.dref(self.sigma)[9]) * float(self.g))
"""))
E.append(('evaluation/door_open_exec_ctrl.py', "KEEP_SLK = (lambda x:", '''OPEN_LEAF_BAND, OPEN_LEAF_VTOL = float(os.environ.get('OPEN_LEAF_BAND', '0') or 0), float(os.environ.get('DC_LEAF_VTOL', '0') or 0)   # 12/30（0＝關）


def leaf_drop(obs, dd, phi, w):
    """開門中：會動的障礙物若在門扇旁 OPEN_LEAF_BAND 內，或離門扇 0.35 m 內而且速度跟門扇那一點一致 ⇒ 就是門扇，不進 CBF。牆點、行人照留。w＝門扇角速度（世界 z，rad/s）。"""
    h = np.asarray(dd['hinge'], float)[:2]; u = np.asarray(dd['dir'], float)[:2]; u = u / max(float(np.linalg.norm(u)), 1e-9); ph = 0.0 if phi is None else float(phi)
    c, s = math.cos(-ph), math.sin(-ph); ue = np.array([c * u[0] - s * u[1], s * u[0] + c * u[1]]); un = np.array([-ue[1], ue[0]]); L = float(dd['w']); out = []
    for o in obs:
        p = np.array([float(o['x']), float(o['y'])]) - h; r, e = float(p @ ue), abs(float(p @ un))
        if not o.get('static') and -0.05 <= r <= L + 0.10 and (e <= OPEN_LEAF_BAND or (OPEN_LEAF_VTOL > 0 and e <= 0.35 and abs(w) * r >= OPEN_LEAF_VTOL and float(np.hypot(*(np.array([float(o.get('vx', 0.0)), float(o.get('vy', 0.0))]) - w * r * un))) <= OPEN_LEAF_VTOL)):
            continue
        out.append(o)
    return out


KEEP_SLK = (lambda x:'''))
E.append(('evaluation/door_close_ctrl.py', "                    keep_.append(o_)\n                obs = keep_\n", """                    keep_.append(o_)
                obs = keep_
                nr_ = [o_ for o_ in keep_ if math.hypot(float(o_['x']) - q[0], float(o_['y']) - q[1]) < float(o_['radius']) + 0.9]
                if nr_ and self.t - getattr(self, '_t_obs_ev', -9.0) > 0.25:   # 12/30 只記錄：關門時底盤旁還有會動的障礙物（查「底盤被突然煞住」用）
                    self._t_obs_ev = self.t; self._ev('swing_obs', phi_deg=round(math.degrees(float(self.phi_now)), 1), near=[[round(float(o_[k_]), 2) for k_ in ('x', 'y', 'radius', 'vx', 'vy')] for o_ in nr_[:4]])
"""))
T = {}
for f, a, b in E:
    s = T.get(f) or open(R + f).read(); n = s.count(a); assert n == 1, (f, n, a[:70]); T[f] = s.replace(a, b)
if '--寫' in sys.argv:
    for f, s in T.items(): open(R + f, 'w').write(s); py_compile.compile(R + f, doraise=True); print('寫好', f)
else:
    import ast
    for f, s in T.items(): ast.parse(s); print('可以裝', f)
