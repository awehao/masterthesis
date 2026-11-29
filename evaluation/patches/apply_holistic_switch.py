#!/usr/bin/env python3
"""在共用全身求解器（door_motm_grasp_ctrl.shared_mpc 與門把抓取的備用建立點）加 HOLISTIC 開關（預設 0＝不變）。
HOLISTIC=1 ⇒ holistic_qp.wrap(self.mpc)：手臂作用模式的 solve 換成 Holistic 反應式 QP；hold／純導航照原求解器。重複執行無作用。
door_motm_grasp_ctrl.py 在 Isaac 凍結清單內 ⇒ 只在兩趟之間（上一趟 rc＝後、下一趟登錄前）套用。"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
P = os.path.join(HERE, 'door_motm_grasp_ctrl.py')
s = open(P, encoding='utf-8').read()
if 'HOLISTIC' in s:
    print('already applied'); sys.exit(0)
HOOK = ("{ind}if os.environ.get('HOLISTIC', '0') == '1':                     # W1／E0 外部基線 Holistic 反應式全身 QP（holistic_qp.py；預設關閉＝原求解器）\n"
        "{ind}    import holistic_qp as _HOL\n"
        "{ind}    _HOL.wrap(self.mpc)\n")
a = "                self.mpc.solve = _solve_h\n            self.wg_log = []\n"
assert s.count(a) == 1, 'shared_mpc anchor'
s = s.replace(a, "                self.mpc.solve = _solve_h\n" + HOOK.format(ind=' ' * 12) + "            self.wg_log = []\n")
b = "            self.mpc = XO.GR.GMPC(rc)\n            self.wg_log = []\n        w0 = time.perf_counter()\n"
assert s.count(b) == 1, 'grasp anchor'
s = s.replace(b, "            self.mpc = XO.GR.GMPC(rc)\n" + HOOK.format(ind=' ' * 12) + "            self.wg_log = []\n        w0 = time.perf_counter()\n")
open(P, 'w', encoding='utf-8').write(s)
print('applied')
