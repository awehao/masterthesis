# 邊走邊更新（圓柱、抽屜把手）：從正式檔產生副本。用法 mk.py <輸出資料夾> <夾取控制器來源> [test]
import sys
M='/home/howardchen/masterthesis/evaluation/'; O=sys.argv[1].rstrip('/')+'/'; CT=sys.argv[2]; TEST=len(sys.argv)>3 and sys.argv[3]=='test'
class F:
    def __init__(s_, src, out): s_.s=open(src,encoding='utf-8').read(); s_.o=out; s_.src=src
    def rep(s_, a, b, n=1):
        assert s_.s.count(a)==n,(s_.o,s_.s.count(a),a[:110]); s_.s=s_.s.replace(a,b)
    def save(s_):
        if TEST: s_.s=s_.s.replace('os.path.abspath(__file__)', repr(s_.src))   # 測試副本放在別的資料夾 ⇒ 模組路徑照正式檔的位置算
        compile(s_.s,s_.o,'exec'); open(O+s_.o,'w',encoding='utf-8').write(s_.s); print('ok',s_.o)
# ---- 監督節點
f=F(M+'motm_b/b_d2_node.py','b_d2_node.py')
a="APP_REL = os.environ.get('D2_APP_REL', '0') == '1'"; assert f.s.count(a)==1; i=f.s.index(a)
f.s=f.s[:i]+'''PICK_UPD = os.environ.get('D2_PICK_UPD', '0') == '1'                  # 12/27 邊走邊更新抓取點（預設關）：原本圓柱、抽屜把手都只在選位時量一次，之後 9–14 s 靠里程走過去（實機會偏 1.5–4 cm）；開 ⇒ 伸手途中兩台相機繼續量，抓取點和底盤停位一起平移到合爪
PICK_UPD_KINDS = os.environ.get('D2_PICK_UPD_KINDS', 'cyl,drawer').split(',')   #   哪幾種目標要更新：cyl 圓柱、drawer 抽屜把手
PICK_UPD_GATE = float(os.environ.get('D2_PICK_UPD_GATE', '0.04'))     #   離目前估計多遠以內才採用（m；機身相機偶爾認到別的東西）；沒量到的時間每多 1 s 放寬 1 cm
PICK_UPD_GATE2 = float(os.environ.get('D2_PICK_UPD_GATE2', '0.012'))  #   收過 3 筆以後的界線（m；每多 1 s 沒量到放寬 1 cm；連續 3 筆都被擋 ⇒ 退回第一種界線，免得鎖在錯的地方）
PICK_UPD_A = float(os.environ.get('D2_PICK_UPD_A', '0.7'))            #   新量測的權重（41 趟真的相機紀錄＋里程誤差模型比過 10 種濾法：0.7 最穩，最近 1 s 中位數落後 0.5 s）
PICK_UPD_LEN = float(os.environ.get('D2_PICK_UPD_LEN', '0.17'))       #   抽屜把手看到的桿長短於這個（m；整根 0.20）⇒ 沿桿方向的中心不可信（會偏 4 cm），只用垂直桿的方向
PICK_UPD_Z = float(os.environ.get('D2_PICK_UPD_Z', '0.20'))           #   手腕相機離圓柱多近以內不採用（m；實機深度相機太近量不到）
'''+f.s[i:]
f.rep('''            self.cyl_obs.append((float(d[9]), p_od))
            self.cyl_obs = self.cyl_obs[-30:]
''','''            self.cyl_obs.append((float(d[9]), p_od))
            self.cyl_obs = self.cyl_obs[-30:]
            if PICK_UPD and 'cyl' in PICK_UPD_KINDS and self.pick_app_t is not None and not self.pick_lifted and getattr(self, 'chain', 'cyl') == 'cyl' and (getattr(self, 'pick_box', None) or {}).get('est_od') is not None:
                if not (len(d) >= 13 and d[11] < 0.5 and np.isfinite(d[12]) and d[12] < PICK_UPD_Z):   # 手腕相機太近 ⇒ 不採用
                    self._pick_upd_in('cyl', self.pick_box['est_od'][:2], self.pick_app_t, float(d[9]), p_od[:2], int(d[11]) if len(d) >= 12 else 0)
''')
f.rep('''            self.hdl_obs.append((float(d[1]), d[6:9].copy()))
            self.hdl_obs = self.hdl_obs[-30:]
''','''            self.hdl_obs.append((float(d[1]), d[6:9].copy()))
            self.hdl_obs = self.hdl_obs[-30:]
            u_ = (self.dr or {}).get('upd0') if PICK_UPD else None      # 邊走邊更新：把手桿中心（原點＋偏航 ⇒ 桿心；偏航的抖動不放大）
            if u_ is not None and self.dr.get('stage') == 'wait_release':
                c_, s_ = math.cos(float(d[8])), math.sin(float(d[8])); b_ = u_['bar']
                p_ = np.array([d[6] + c_ * b_[0] - s_ * b_[1], d[7] + s_ * b_[0] + c_ * b_[1]])
                if len(d) >= 10 and np.isfinite(d[9]) and d[9] < PICK_UPD_LEN:   # 太近、只看到半截桿 ⇒ 沿桿方向維持現在的估計
                    q_ = u_['h0'] + (getattr(self, '_pu', {}).get('drawer') or dict(d=np.zeros(2)))['d']; p_ = p_ + np.array([c_, s_]) * float((q_ - p_) @ np.array([c_, s_]))
                self._pick_upd_in('drawer', u_['h0'], u_['t'], float(d[1]), p_, -1)
''')
f.rep('''                    dr['stage'] = 'wait_release'
                    self.event('dr_flow_sent', dist=round(dd_, 3), rd=round(rd_, 3))
''','''                    dr['stage'] = 'wait_release'
                    self.event('dr_flow_sent', dist=round(dd_, 3), rd=round(rd_, 3))
                    if PICK_UPD and 'drawer' in PICK_UPD_KINDS and dr.get('pose_vis'):   # 送出時的把手桿中心（里程座標）與它在抽屜座標裡的位置
                        h_ = np.asarray(R_.D.handle_T(0.0), float)[:2, 3]; y_ = float(dr['pose_vis'][2]); v_ = h_ - np.asarray(dr['pose_vis'][:2], float)
                        dr['upd0'] = dict(h0=h_.copy(), t=t, bar=(math.cos(y_) * v_[0] + math.sin(y_) * v_[1], -math.sin(y_) * v_[0] + math.cos(y_) * v_[1]))
''')
f.rep("""        def _xs_in(self, m):
""","""        def _xs_in(self, m):
            if PICK_UPD and '"what": "pick_retarget_end"' in m.data:   # 合爪：不再更新；記下控制器實際用的總平移（抽屜的後續動作照這個改）
                try:
                    e_ = json.loads(m.data); U_ = getattr(self, '_pu', {}).get(e_['kind'])
                    if U_ is not None:
                        U_['end'] = np.asarray(e_['d'], float)
                except Exception:                                      # noqa: BLE001
                    pass
""")
f.rep("""                dr['q_open'] = float(dr['pick_dr_released'].get('q_open', R_.OPEN_M))
                pre_ = dr.get('pre_obs')
""","""                dr['q_open'] = float(dr['pick_dr_released'].get('q_open', R_.OPEN_M))
                pre_ = dr.get('pre_obs')
                e_ = (getattr(self, '_pu', {}).get('drawer') or {}).get('end') if PICK_UPD else None
                if e_ is not None and dr.get('pose_vis'):              # 抽屜模型平移到合爪時量到的位置；先算好的觀察位一起平移
                    p_ = dr['pose_vis'] = [float(dr['pose_vis'][0]) + float(e_[0]), float(dr['pose_vis'][1]) + float(e_[1]), float(dr['pose_vis'][2])]; R_.D.set_pose(*p_)
                    self.event('dr_pose_updated', d_mm=[round(float(x_) * 1e3, 1) for x_ in e_])
                    if pre_ is not None:
                        pre_['shift'] = e_.copy()
""")
f.rep("""            elif st == 'obs_sel' and dr['box']['done']:
                sel = dr['box']['sel']
""","""            elif st == 'obs_sel' and dr['box']['done']:
                sel = dr['box']['sel']
                e_ = dr['box'].pop('shift', None)
                if sel is not None and e_ is not None:
                    To_ = np.array(sel['T_obs'], float); To_[:2, 3] += e_; c_ = np.array(sel['c'], float); c_[:2] += e_; b_ = np.array(sel['base'], float); b_[:2] += e_
                    sel = dr['box']['sel'] = dict(sel, T_obs=To_.tolist(), c=c_.tolist(), base=b_.tolist())
""")
a="        def _cyl_fuse(self, t):\n"; assert f.s.count(a)==1
f.s=f.s.replace(a,'''        def _pick_upd_in(self, kind, e0, t0, to_, p_, src):
            """伸手途中的一筆量測（擷取時刻 to_、里程座標 p_、相機 src）⇒ 夠近現在的估計才收、平滑後＝新的位置；相對送出時的估計 e0 的總平移送給控制器。合爪以後控制器自己不收。"""
            U_ = self.__dict__.setdefault('_pu', {}).setdefault(kind, dict(d=np.zeros(2), t=None, n=0, ok=0, rr=0, rej=0, ev=-9.0, end=None))
            if U_['end'] is not None:                                  # 已經合爪
                return
            e_ = np.asarray(p_, float)[:2] - np.asarray(e0, float)[:2] - U_['d']; g_ = (PICK_UPD_GATE if U_['ok'] < 3 or U_['rr'] >= 3 else PICK_UPD_GATE2) + 0.01 * max(to_ - (U_['t'] or t0), 0.0)
            if float(np.hypot(*e_)) > g_:
                U_['rej'] += 1; U_['rr'] += 1; return
            U_['ok'] += 1; U_['rr'] = 0; U_['t'] = to_; dn_ = U_['d'] + (1.0 if U_['ok'] == 1 else PICK_UPD_A) * e_
            if float(np.hypot(*(dn_ - U_['d']))) < 3e-4:
                return
            U_['d'] = dn_; U_['n'] += 1
            self.p_ho.publish(String(data=json.dumps(dict(what='pick_upd', upd=dict(kind=kind, d=[float(dn_[0]), float(dn_[1])], t_obs=to_)))))
            if U_['n'] == 1 or to_ - U_['ev'] >= 1.0:
                U_['ev'] = to_; self.event('pick_upd', kind=kind, d_mm=[round(float(x_) * 1e3, 1) for x_ in dn_], n=U_['ok'], src=int(src), rej=U_['rej'])

'''+a); f.save()
# ---- 世界節點
f=F(M+'motm_dry/world_d2_node.py','world_d2_node.py')
a="        if d_.get('what') == 'app':                                   # 單一控制器：接近開始（觀測觸發；監督端送）\n"
f.rep(a,'''        if d_.get('what') == 'pick_upd':                              # 邊走邊更新：抓取點平移（相對送出的封包；里程座標）⇒ 下一拍快照帶給控制器
            if self.stage == 'run' and getattr(self, 'pick_app_sent', None) is not None:
                runner.extra = dict(getattr(runner, 'extra', None) or {}, pick_upd=dict(d_['upd']))
            return
'''+a)
import os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import mk_doorphi; f.s = mk_doorphi.patch(f.s)   # 光達修正里程開著、手抓著門把時：門開幾度由手的位置算（跟估計位置同一個來源；取代原本「不核殼–桿距離」）
f.save()
# ---- 工作程序
f=F(M+'door_ahead_exec.py','door_ahead_exec.py')
a="            if snap.get('obj_detached') and mode == 'pick' and getattr(ctrl, 'obj_release', False):"; assert f.s.count(a)==1; i=f.s.index(a)
f.s=f.s[:i]+'''            if snap.get('pick_upd') is not None and mode == 'pick' and hasattr(ctrl, 'retarget'):   # 邊走邊更新抓取點（監督節點持續看相機）
                ctrl.retarget(snap['pick_upd'])
'''+f.s[i:]; f.save()
# ---- 夾取控制器
f=F(CT,'door_pick_ctrl.py')
a="REF_VTOP = float(os.environ.get('PICK_REF_VTOP', '0.30'))"; assert f.s.count(a)==1; i=f.s.index(a); j=f.s.index('\n',i)+1
f.s=f.s[:j]+"UPD_V = float(os.environ.get('PICK_UPD_V', '0.04'))                     # 邊走邊更新：抓取點與底盤停位一起平移的速度上限（m/s）；沒有收到更新 ⇒ 不作用\n"+f.s[j:]
a="    def _solve(self, q):\n"; i=f.s.index(a,f.s.index('class TablePickCtrl'))
f.s=f.s[:i]+'''    RT_KIND = 'cyl'                                                   # 邊走邊更新：這個控制器收哪一種目標的更新

    def _rt_ok(self):
        """現在能不能平移抓取點：只在合爪之前。"""
        return type(self) is TablePickCtrl and self.phase == 'APPROACH'

    def retarget(self, u):
        """邊走邊更新：u['d']＝抓取點相對原封包的總平移（里程座標 x, y）。只記目標，實際平移由 _rt_step 每拍慢慢做。"""
        if u.get('kind') == self.RT_KIND and self._rt_ok():
            self._rt_g = np.asarray(u['d'], float)[:2].copy()

    def _rt_step(self):
        """接近段每拍：抓取點、底盤停位、照導航的抓取底盤位一起平移（≤UPD_V）；合爪後凍結。"""
        g_ = getattr(self, '_rt_g', None)
        if g_ is None:
            return
        if not self._rt_ok():
            if not getattr(self, '_rt_end', False):
                self._rt_end = True; self._ev('pick_retarget_end', kind=self.RT_KIND, d=[round(float(x_), 5) for x_ in getattr(self, '_rt_d', np.zeros(2))])
            return
        c_ = getattr(self, '_rt_d', np.zeros(2)); e_ = g_ - c_; n_ = float(np.hypot(*e_))
        if n_ < 1e-6:
            return
        d_ = e_ * min(1.0, UPD_V * DT / n_); self._rt_d = c_ + d_
        self.T_grasp = self.T_grasp.copy(); self.T_grasp[:2, 3] += d_
        if getattr(self, '_bg', None) is not None:
            self._bg = np.asarray(self._bg, float) + d_
        if self.app_prof is not None and self.app_prof.get('base_goal') is not None:
            b_ = list(self.app_prof['base_goal']); b_[0] += float(d_[0]); b_[1] += float(d_[1]); self.app_prof = dict(self.app_prof, base_goal=b_)
        if self.flow is not None:
            b_ = list(self.flow['b0']); b_[0] += float(d_[0]); b_[1] += float(d_[1]); self.flow = dict(self.flow, b0=b_)
        self._rt_moved()
        if self.t - getattr(self, '_rt_ev', -9.0) >= 1.0:
            self._rt_ev = self.t; self._ev('pick_retarget', kind=self.RT_KIND, d_mm=[round(float(x_) * 1e3, 1) for x_ in self._rt_d], goal_mm=[round(float(x_) * 1e3, 1) for x_ in g_])

    def _rt_moved(self):
        pass

'''+f.s[i:]
f.rep("        if self.n_step % NPH == 0 and self.phase == 'RETURN' and self.stop is None and not self.done:","        if self.n_step % NPH == 0 and getattr(self, '_rt_g', None) is not None:\n            self._rt_step()                                           # 邊走邊更新抓取點（沒收到更新 ⇒ 不執行）\n        if self.n_step % NPH == 0 and self.phase == 'RETURN' and self.stop is None and not self.done:"); f.save()
# ---- 抽屜控制器
f=F(M+'door_drawer_ctrl.py','door_drawer_ctrl.py')
f.rep("    def _bg_window(self, qp, v_max=None):\n",'''    RT_KIND = 'drawer'                                                # 邊走邊更新：把手

    def _rt_ok(self):
        return self.task == 'handle' and not getattr(self, 'close_mode', False) and self.phase in ('UNFOLD', 'APPROACH')

    def _rt_moved(self):
        """抽屜的淨空模型跟著平移（每差 2 mm 更新一次；模型重建有成本）。"""
        l_ = getattr(self, '_rt_pose', None)
        if l_ is None:
            l_ = self._rt_pose = (float(D.POSE[0]), float(D.POSE[1]), float(D.YAW), np.zeros(2))
        if float(np.hypot(*(self._rt_d - l_[3]))) >= 0.002:
            self._rt_pose = (l_[0], l_[1], l_[2], self._rt_d.copy()); D.set_pose(l_[0] + float(self._rt_d[0]), l_[1] + float(self._rt_d[1]), l_[2])

'''+"    def _bg_window(self, qp, v_max=None):\n"); f.save()
