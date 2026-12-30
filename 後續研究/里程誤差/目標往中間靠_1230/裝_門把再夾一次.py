"""回程關門：夾門把沒夾牢（手指只搭到邊緣）⇒ 張開、手再伸深 DC_REGRASP 公尺、再夾一次；最多 1 次。預設 0＝關（沒夾牢就停，原行為）。
DC_TEST_MISS=1 只給測試用：故意把第一次當成沒夾牢。"""
import ast
P='/home/howardchen/masterthesis/evaluation/door_close_ctrl.py'; s=open(P).read()
if 'DC_REGRASP' in s: raise SystemExit('已經裝過')
a="DEEP = float(os.environ.get('DC_DEEP', '0'))"; assert s.count(a)==1
s=s.replace(a,"REGRASP = float(os.environ.get('DC_REGRASP', '0'))                   # 12/30（預設 0＝關）：關門夾門把沒夾牢 ⇒ 張開、再伸深這麼多公尺、再夾一次（最多 1 次；第 1360、1375 趟手指只搭到把手邊緣）\nTEST_MISS = os.environ.get('DC_TEST_MISS', '0') == '1'               # 只給測試用：第一次故意當成沒夾牢\n"+a)
b="""        if self.phase == 'CONFIRM':
            self.n_ev = self.n_ev + 1 if self._held_bar() else 0
"""
c="""            elif el > PK.EVID_TO_S:
                self._stop('door_close_grasp_evidence_timeout',"""
assert s.count(b)==1 and s.count(c)==1
s=s.replace(b,"""        if self.phase == 'CONFIRM':
            if getattr(self, '_rg_t', None) is not None:                  # 再夾一次：等手指張開（≥7.5 mm 或 0.8 s）⇒ 目標沿工具軸再深 ⇒ 回閉爪
                fm_ = self.finger_meas
                if (fm_ is not None and float(np.min(fm_)) >= 0.0075) or self.t - self._rg_t > 0.8:
                    self.T_grasp = self.T_grasp.copy(); self.T_grasp[:3, 3] = self.T_grasp[:3, 3] + REGRASP * self.T_grasp[:3, 2]
                    self._rg_t, self.n_ev = None, 0
                    self._goto('CLOSE', retry=1, dz_mm=round(REGRASP * 1e3, 1))
                return
            self.n_ev = self.n_ev + 1 if self._held_bar() and not (TEST_MISS and not getattr(self, '_rg_n', 0)) else 0
""")
s=s.replace(c,"""            elif el > (RG_TO_S if REGRASP > 0.0 else PK.EVID_TO_S) and REGRASP > 0.0 and not getattr(self, '_rg_n', 0):
                self._rg_n, self._rg_t, self.finger_cmd, self.n_ev = 1, self.t, P.FINGER_OPEN, 0
                self._ev('pick_door_regrasp', finger=None if self.finger_meas is None else [round(float(x), 5) for x in self.finger_meas], force=None if self.finger_force is None else [round(float(x), 3) for x in self.finger_force])
"""+c)
s=s.replace("TEST_MISS = os","RG_TO_S = 1.2                                                        # 開著再夾一次時，第一次等這麼久沒夾牢就重夾（原本等滿 PK.EVID_TO_S 才停）\nTEST_MISS = os",1)
ast.parse(s); open(P,'w').write(s); print('裝好')
