#!/usr/bin/env python3
"""12/26 新版失敗的地方換回原本做法／補上既有規則（整晚 Isaac：原本 24/26、新版 14/26）。三個開關，都不設＝原行為逐值不變：
  PATH_RAW_DOOR=R  車在門外側（臥室）而且目標在門軸 R 公尺內 ⇒ 用原本的路徑（不把行人往前推、不磨平）。581、615、578、610。
  GRASP_FB_TICKS=1 抓門把段也用其他段已有的規則：求解結果「底盤後處理改動」時，連續 ≤3 拍照備援命令走、下一拍重解（原本一拍就整趟停）。619。
  PICK_LOST_N=2    連續 2 拍沒有夾住的證據才算掉（原本 1 拍；夾力常有 0.01 s 的瞬間變小，原本的版本 25 趟有 11 趟也有）。602。
用法：patch_c18.py（只檢查）；patch_c18.py --write（寫入；沒有任何模擬在跑時才能用）。"""
import os
import sys

R = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
N = 'src/ammr_wholebody_mpc/ammr_wholebody_mpc/gmpc_task_node.py'
G, P, D = 'evaluation/door_motm_grasp_ctrl.py', 'evaluation/door_pick_ctrl.py', 'evaluation/door_drawer_ctrl.py'
E = [
    (N, "        self._t_psm, self._t_hits, self._t_psm_n = float(os.environ.get('PATH_SMOOTH', '0') or 0), None, 0\n",
     "        self._t_psm, self._t_hits, self._t_psm_n = float(os.environ.get('PATH_SMOOTH', '0') or 0), None, 0\n"
     "        # 12/26 PATH_RAW_DOOR=R（m；預設 0＝不用）：見 _t_raw。\n"
     "        self._t_raw_r, self._t_goal_xy = float(os.environ.get('PATH_RAW_DOOR', '0') or 0), None\n"),
    (N, "                    self._t_sp.step(ts_, np.array(ps_[:2]))\n"
        "                    m.ranges = [float(x_) for x_ in self._t_ps.plan_scan(",
     "                    self._t_sp.step(ts_, np.array(ps_[:2]))\n"
     "                    if not self._t_raw(ps_[1]):\n"
     "                        m.ranges = [float(x_) for x_ in self._t_ps.plan_scan("),
    (N, "    def _t_smooth(self, msg):\n",
     "    def _t_raw(self, y):\n"
     "        \"\"\"PATH_RAW_DOOR=R：車在門外側（臥室，y < −0.3）而且目標在門軸（地圖原點）R 公尺內——開往門把、回程繞過打開的門去關門——\n"
     "        ⇒ 這一段用原本的路徑：不把行人往前推、不磨平。原因（12/26 整晚 Isaac）：往前推讓路線往左甩 2 m 多，相機看不到門把（581、615）；\n"
     "        磨平會切過打開的門扇尾端（門扇尾端在光達盲區，磨平不知道它在那裡），車離門扇從 28 cm 變成 10 cm（578、610）。\"\"\"\n"
     "        g_ = self._t_goal_xy\n"
     "        return self._t_raw_r > 0.0 and y < -0.3 and (g_ is None or math.hypot(g_[0], g_[1]) < self._t_raw_r)\n"
     "\n"
     "    def _t_smooth(self, msg):\n"),
    (N, "        if self._t_psm > 0.0 and not self._t_internal and len(msg.poses) >= 3:\n"
        "            try:\n"
        "                msg = self._t_smooth(msg)\n",
     "        raw_ = False\n"
     "        if self._t_raw_r > 0.0 and not self._t_internal and len(msg.poses):\n"
     "            self._t_goal_xy = (msg.poses[-1].pose.position.x, msg.poses[-1].pose.position.y)\n"
     "            b_ = self._lookup_robot_pose()\n"
     "            raw_ = b_ is not None and self._t_raw(float(b_[1]))\n"
     "            if raw_ != getattr(self, '_t_raw_was', None):\n"
     "                self._t_raw_was = raw_\n"
     "                self.get_logger().info(f'PATH_RAW_DOOR：{\"門外側、目標在門邊 ⇒ 用原本的路徑\" if raw_ else \"照新的路徑（往前推＋磨平）\"}')\n"
     "        if self._t_psm > 0.0 and not raw_ and not self._t_internal and len(msg.poses) >= 3:\n"
     "            try:\n"
     "                msg = self._t_smooth(msg)\n"),
    (G, "            return np.asarray(r.u_opt, float), np.zeros(6), 0.0, None   # 導航期（或嚴格停車等待）：手臂保持（同一求解，arm hold）\n"
        "        if ck.get('fallback') or ck.get('failed') or not ck.get('seq_consistent', False) or r.u_arm_seq is None or r.status != 'solved':\n"
        "            return np.asarray(r.u_opt, float), None, 'wgmpc:%s/%s/%s' % (r.status, ck.get('fallback'), ck.get('failed')), None\n"
        "        return np.asarray(r.u_opt, float), np.asarray(r.u_arm_seq[0], float), 0.0, None\n",
     "            return np.asarray(r.u_opt, float), np.zeros(6), 0.0, None   # 導航期（或嚴格停車等待）：手臂保持（同一求解，arm hold）\n"
     "        if ck.get('fallback') or ck.get('failed') or not ck.get('seq_consistent', False) or r.u_arm_seq is None or r.status != 'solved':\n"
     "            if GRASP_FB:                                              # 12/26 第 619 趟：一拍「底盤後處理改動」就整趟停；其他段（穿門、取物、開門）早就容許連續幾拍（wg_result，Isaac 93）⇒ 同一條規則；命令照樣經過後面的限制與停止核對\n"
     "                import door_pass_ctrl as _PASS\n"
     "                u_, _s = _PASS.wg_result(self, r, src)\n"
     "                if u_ is not None:\n"
     "                    return u_[:3], u_[3:], 0.0, None\n"
     "            return np.asarray(r.u_opt, float), None, 'wgmpc:%s/%s/%s' % (r.status, ck.get('fallback'), ck.get('failed')), None\n"
     "        self._fb_run = 0\n"
     "        return np.asarray(r.u_opt, float), np.asarray(r.u_arm_seq[0], float), 0.0, None\n"),
    (G, "\n\nclass MovingGraspCtrl",
     "\nGRASP_FB = os.environ.get('GRASP_FB_TICKS', '0') not in ('', '0')      # 12/26 抓門把段也容許「底盤後處理改動」連續幾拍照備援命令走（拍數同 WG_FB_TICKS，預設 3）；預設關＝原行為（一拍就停）\n"
     "\n\nclass MovingGraspCtrl"),
    (P, "    def _held(self):\n",
     "    def _lost(self):\n"
     "        \"\"\"連續 LOST_N 拍沒有夾住的證據才算掉（1＝原行為）。\"\"\"\n"
     "        self._lost_n = 0 if self._held() else getattr(self, '_lost_n', 0) + 1\n"
     "        return self._lost_n >= LOST_N\n"
     "\n"
     "    def _held(self):\n"),
    (P, "            if not self._held():\n                self._stop('lost_during_carry')\n",
     "            if self._lost():\n                self._stop('lost_during_carry')\n"),
    (P, "            if not self.binned and not self._held():\n                self._stop('lost_during_return')\n",
     "            if not self.binned and self._lost():\n                self._stop('lost_during_return')\n"),
    (P, "            if self.phase == 'BIN_MOVE' and not self._held():\n",
     "            if self.phase == 'BIN_MOVE' and self._lost():\n"),
    (D, "            if not self._held():\n                self._stop('lost_during_carry')\n",
     "            if self._lost():\n                self._stop('lost_during_carry')\n"),
]
AFTER = [(P, "CONTACT_N = ", "LOST_N = int(os.environ.get('PICK_LOST_N', '1'))                      # 12/26 連續幾拍（0.05 s）沒有夾住的證據才算掉；1＝原行為。夾力常有 0.01 s 的瞬間變小（圓柱已固定在夾爪上、沒有真的掉），第 602 趟因此整趟停\n")]


def main():
    T = {}
    for f, a, b in E:
        s = T.setdefault(f, open(os.path.join(R, f), encoding='utf-8').read())
        if s.count(b) == 1 and s.count(a) - b.count(a) == 0:
            print('已經是新的：', f, repr(a[:60])); continue
        if s.count(a) != 1:
            sys.exit('找不到唯一位置（%d 處）：%s %r' % (s.count(a), f, a[:90]))
        T[f] = s.replace(a, b, 1)
    for f, key, line in AFTER:
        s = T[f]
        if line in s:
            print('已經是新的：', f, key); continue
        i = s.index('\n' + key) + 1
        j = s.index('\n', i) + 1
        T[f] = s[:j] + line + s[j:]
    for f, s in T.items():
        compile(s, f, 'exec')
        if '--write' in sys.argv:
            p = os.path.join(R, f); m = os.stat(p).st_mode
            open(p + '.new', 'w', encoding='utf-8').write(s); os.chmod(p + '.new', m); os.replace(p + '.new', p)
        print('OK', f, '（已寫入）' if '--write' in sys.argv else '（只檢查）')


if __name__ == '__main__':
    main()
