# 把「卡住就換路」接進導航節點（整晚 Isaac 跑完、對照台證實有用之後才執行；預設不用）
import ast, os, sys
p = '/home/howardchen/masterthesis/src/ammr_wholebody_mpc/ammr_wholebody_mpc/gmpc_task_node.py'
t = open(p, encoding='utf-8').read()
def rep(a, b):
    global t
    assert t.count(a) == 1, (t.count(a), a[:90]); t = t.replace(a, b)
rep("                self._t_ps, self._t_ps_pub = _PS, self.create_publisher(_LS, '/scan_plan', _QS)\n",
    "                self._t_ps, self._t_ps_pub = _PS, self.create_publisher(_LS, '/scan_plan', _QS)\n"
    "            # 12/26 GAP_BLOCK=1（預設關；要同時有 PLAN_PEDS=1、PLANNER_SCAN=/scan_plan）：一般導航時卡在縫口 ⇒ 在前方路上畫一道只給規劃器看的牆（evaluation/gap_block.py）；CBF、Shield、追蹤都不變。\n"
    "            self._t_gb, self._t_gb_plan = None, (None, 0.0)\n"
    "            if self._t_ps_pub is not None and os.environ.get('GAP_BLOCK') in ('1', '2'):\n"
    "                import gap_block as _GB\n"
    "                self._t_gbm, self._t_gb, self._t_gb_n, self._t_gb_fe = _GB, _GB.GapBlock(), 0, os.environ.get('GAP_BLOCK') == '2'   # 2＝完整任務（本節點只當前端）也用；手臂做事時車在目標 1 m 內，不會觸發\n")
rep("                    m.ranges = [float(x_) for x_ in self._t_ps.plan_scan(ps_, rg_, float(m.angle_min), float(m.angle_increment), self._t_sp.G, blind=self._t_sp.blind)]\n",
    "                    rp_ = self._t_ps.plan_scan(ps_, rg_, float(m.angle_min), float(m.angle_increment), self._t_sp.G, blind=self._t_sp.blind)\n"
    "                    if self._t_gb is not None and self._t_mode == 'idle' and self._t_region is None and (self._t_gb_fe or not self._t_frontend) and self._t_gb_plan[0] is not None:   # 任務模式（停下來讓手臂做事）不算卡住\n"
    "                        pw_ = [k_.x[:2] for k_ in self._t_sp.G if float(np.hypot(*k_.x[2:4])) >= 0.08]\n"
    "                        P_, tp_ = self._t_gb_plan\n"
    "                        self._t_gb.update(ts_, ps_, P_[-1], P_, tp_, self._t_gbm.static_pts(ps_, rg_, float(m.angle_min), float(m.angle_increment), pw_, blind=self._t_sp.blind), pw_)\n"
    "                        rp_ = self._t_gb.apply(ps_, rp_, float(m.angle_min), float(m.angle_increment), self._t_sp.blind)\n"
    "                        while self._t_gb_n < len(self._t_gb.log):\n"
    "                            self.get_logger().info(f'GAP_BLOCK {self._t_gb.log[self._t_gb_n]}'); self._t_gb_n += 1\n"
    "                    m.ranges = [float(x_) for x_ in rp_]\n")
rep("    def _plan_cb(self, msg):\n",
    "    def _plan_cb(self, msg):\n"
    "        if getattr(self, '_t_gb', None) is not None and not self._t_internal and len(msg.poses) >= 2:\n"
    "            self._t_gb_plan = (np.array([[p_.pose.position.x, p_.pose.position.y] for p_ in msg.poses], float), self.get_clock().now().nanoseconds * 1e-9)\n")
ast.parse(t)
if '--write' in sys.argv:
    open(p + '.new', 'w', encoding='utf-8').write(t); os.replace(p + '.new', p); print('寫入')
else:
    print('可以套用（沒寫入）')
