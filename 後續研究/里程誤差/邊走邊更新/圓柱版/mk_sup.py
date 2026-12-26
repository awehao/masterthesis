# 監督副本：伸手途中持續用相機更新圓柱位置 ⇒ 抓取點與底盤停位的平移送給控制器
f='/tmp/claude-1000/s/234175212920/scratchpad/live/b_d2_node.py'; s=open(f,encoding='utf-8').read()
def rep(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a[:100]); s=s.replace(a,b)
a="APP_REL = os.environ.get('D2_APP_REL', '0') == '1'"; assert s.count(a)==1; i=s.index(a)
s=s[:i]+'''PICK_UPD = os.environ.get('D2_PICK_UPD', '0') == '1'                  # 12/26 深夜 邊走邊更新抓取點（預設關）：原本只在選位時量一次圓柱，之後 14 s 靠里程走過去；開 ⇒ 伸手途中機身／手腕相機的新量測持續平移抓取點與底盤停位
PICK_UPD_GATE = float(os.environ.get('D2_PICK_UPD_GATE', '0.04'))     #   離目前估計多遠以內才採用（m；機身相機偶爾認到別的東西）；沒看到的時間每多 1 s 放寬 5 mm
PICK_UPD_WIN = float(os.environ.get('D2_PICK_UPD_WIN', '1.0'))        #   取最近多久的量測中位數（s）
PICK_UPD_N = int(os.environ.get('D2_PICK_UPD_N', '3'))                #   至少幾筆
PICK_UPD_Z = float(os.environ.get('D2_PICK_UPD_Z', '0.20'))           #   手腕相機離圓柱多近以內不採用（m；實機深度相機太近量不到）
'''+s[i:]
rep('''            self.cyl_obs.append((float(d[9]), p_od))
            self.cyl_obs = self.cyl_obs[-30:]
''','''            self.cyl_obs.append((float(d[9]), p_od))
            self.cyl_obs = self.cyl_obs[-30:]
            if PICK_UPD:
                self._pick_upd_in(float(d[9]), p_od, float(d[11]) if len(d) >= 12 else 0.0, float(d[12]) if len(d) >= 13 else float('nan'))
''')
a="        def _cyl_fuse(self, t):\n"; assert s.count(a)==1
s=s.replace(a,'''        def _pick_upd_in(self, to_, p_od, src, zc):
            """伸手途中的一筆圓柱量測（擷取時刻 to_、里程座標 p_od、相機 src、相機到物體深度 zc）⇒ 夠近現在的估計才收；最近幾筆的中位數＝新的位置；位移（相對送出時的估計）送控制器。"""
            if self.pick_app_t is None or getattr(self, '_pu_done', False) or getattr(self, 'chain', 'cyl') != 'cyl' or getattr(self, 'pick_box', None) is None or self.pick_box.get('est_od') is None:
                return
            xs_ = self.xstate or ''
            if self.pick_lifted or '"phase": "CLOSE"' in xs_ or '"phase": "CONFIRM"' in xs_:
                self._pu_done = True
                self.event('pick_upd_end', n=getattr(self, '_pu_n', 0), rej=getattr(self, '_pu_rej', 0), d_mm=[round(float(x_) * 1e3, 1) for x_ in getattr(self, '_pu_d', np.zeros(2))], last=None if getattr(self, '_pu_t', None) is None else round(to_ - self._pu_t, 2))
                return
            if src < 0.5 and np.isfinite(zc) and zc < PICK_UPD_Z:
                return
            e0_ = np.asarray(self.pick_box['est_od'][:2], float); d_ = getattr(self, '_pu_d', np.zeros(2)); tl_ = getattr(self, '_pu_t', None) or self.pick_app_t
            g_ = PICK_UPD_GATE + 0.005 * max(to_ - tl_, 0.0)
            if float(np.hypot(*(np.asarray(p_od[:2], float) - e0_ - d_))) > g_:
                self._pu_rej = getattr(self, '_pu_rej', 0) + 1; return
            self._pu_q = [r_ for r_ in getattr(self, '_pu_q', []) if to_ - r_[0] <= PICK_UPD_WIN] + [(to_, np.asarray(p_od[:2], float).copy())]; self._pu_t = to_
            if len(self._pu_q) < PICK_UPD_N:
                return
            dn_ = np.median(np.array([r_[1] for r_ in self._pu_q]), 0) - e0_
            if float(np.hypot(*(dn_ - d_))) < 3e-4:
                return
            self._pu_d = dn_; self._pu_n = getattr(self, '_pu_n', 0) + 1
            self.p_ho.publish(String(data=json.dumps(dict(what='pick_upd', upd=dict(kind='cyl', d=[float(dn_[0]), float(dn_[1])], t_obs=to_)))))
            if self._pu_n == 1 or to_ - getattr(self, '_pu_ev', -9.0) >= 1.0:
                self._pu_ev = to_; self.event('pick_upd', d_mm=[round(float(x_) * 1e3, 1) for x_ in dn_], n=len(self._pu_q), src=int(src), rej=getattr(self, '_pu_rej', 0))

'''+a)
open(f,'w',encoding='utf-8').write(s); compile(s,f,'exec'); print('sup ok')
# 世界節點
f='/tmp/claude-1000/s/234175212920/scratchpad/live/world_d2_node.py'; s=open(f,encoding='utf-8').read()
a="        if d_.get('what') == 'app':                                   # 單一控制器：接近開始（觀測觸發；監督端送）\n"; assert s.count(a)==1
s=s.replace(a,'''        if d_.get('what') == 'pick_upd':                              # 邊走邊更新：抓取點平移（相對送出的封包；里程座標）⇒ 下一拍快照帶給控制器
            if self.stage == 'run' and getattr(self, 'pick_app_sent', None) is not None:
                runner.extra = dict(getattr(runner, 'extra', None) or {}, pick_upd=dict(d_['upd']))
            return
'''+a); open(f,'w',encoding='utf-8').write(s); compile(s,f,'exec'); print('world ok')
# 工作程序
f='/tmp/claude-1000/s/234175212920/scratchpad/live/door_ahead_exec.py'; s=open(f,encoding='utf-8').read()
a="            if snap.get('obj_detached') and mode == 'pick' and getattr(ctrl, 'obj_release', False):"; assert s.count(a)==1; i=s.index(a)
s=s[:i]+'''            if snap.get('pick_upd') is not None and mode == 'pick' and hasattr(ctrl, 'retarget'):   # 邊走邊更新抓取點（監督持續看相機）
                ctrl.retarget(snap['pick_upd'])
'''+s[i:]; open(f,'w',encoding='utf-8').write(s); compile(s,f,'exec'); print('exec ok')
# 控制器
f='/tmp/claude-1000/s/234175212920/scratchpad/live/door_pick_ctrl.py'; s=open(f,encoding='utf-8').read()
a="REF_HOLD = os.environ.get('PICK_REF_HOLD', '1') == '1'"; assert s.count(a)==1; i=s.index(a); j=s.index('\n',i)+1
s=s[:j]+"UPD_V = float(os.environ.get('PICK_UPD_V', '0.04'))                     # 邊走邊更新：抓取點與底盤停位一起平移的速度上限（m/s）；沒有收到更新 ⇒ 不作用\n"+s[j:]
a="    def _hold_line(self, X, qp):\n"; assert s.count(a)==1
s=s.replace(a,'''    def retarget(self, u):
        """邊走邊更新：u['d']＝抓取點相對原封包的總平移（里程座標 x, y）。只記目標，實際平移由 _rt_step 每拍慢慢做。"""
        if self.phase == 'APPROACH' and type(self) is TablePickCtrl and u.get('kind', 'cyl') == 'cyl':
            self._rt_g = np.asarray(u['d'], float)[:2].copy()

    def _rt_step(self):
        """接近段每拍：抓取點、底盤停位、照導航的抓取底盤位一起平移（≤UPD_V）；合爪後凍結。"""
        g_ = getattr(self, '_rt_g', None)
        if g_ is None or self.phase != 'APPROACH':
            return
        c_ = getattr(self, '_rt_d', np.zeros(2)); e_ = g_ - c_; n_ = float(np.hypot(*e_))
        if n_ < 1e-6:
            return
        d_ = e_ * min(1.0, UPD_V * DT / n_); self._rt_d = c_ + d_
        self.T_grasp[:2, 3] += d_; self._bg = self._bg + d_
        if self.app_prof is not None and self.app_prof.get('base_goal') is not None:
            b_ = list(self.app_prof['base_goal']); b_[0] += float(d_[0]); b_[1] += float(d_[1]); self.app_prof = dict(self.app_prof, base_goal=b_)
        if self.flow is not None:
            b_ = list(self.flow['b0']); b_[0] += float(d_[0]); b_[1] += float(d_[1]); self.flow = dict(self.flow, b0=b_)
        if self.t - getattr(self, '_rt_ev', -9.0) >= 1.0:
            self._rt_ev = self.t; self._ev('pick_retarget', d_mm=[round(float(x_) * 1e3, 1) for x_ in self._rt_d], goal_mm=[round(float(x_) * 1e3, 1) for x_ in g_])

'''+a)
open(f,'w',encoding='utf-8').write(s); compile(s,f,'exec'); print('ctrl ok')
