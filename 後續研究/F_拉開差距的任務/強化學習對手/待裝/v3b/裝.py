"""強化學習對手：「手的目標不動，底盤就停」改成只在夾爪正在合（或等確認）時才停。用法：裝.py <evaluation 資料夾>。Isaac／快速模擬沒在跑時才裝。
原因：夾圓柱、抓抽屜把手之前，手的目標也是不動的（在等車到站位）⇒ 車離站位還有 30 cm 就停住，整整 30 秒後逾時（r7nav_A5、r7nav_A1）。是接法的錯，不是策略的錯。"""
import ast, sys
D = sys.argv[1].rstrip('/') + '/'
def ed(f, pairs):
    s = open(D + f).read()
    for a, b, n in pairs:
        assert s.count(a) == n, (f, a[:60], s.count(a)); s = s.replace(a, b)
    ast.parse(s); open(D + f, 'w').write(s); print(f, 'OK')
ed('rl_base.py', [('dt, st, phi=None):', 'dt, st, phi=None, shut=None):', 1),
                  ('if _P.v2 and ob[39] == 0.0: u = np.zeros(3)', 'if _P.v2 and ob[39] == 0.0 and shut is not False: u = np.zeros(3)', 1)])
ed('holistic_qp.py', [("phi=arm.get('leaf_phi'))", "phi=arm.get('leaf_phi'), shut=arm.get('shut'))", 1)])
P = "arm['leaf_phi'] = getattr(self, 'phi_now', None)          # 只有強化學習對手會讀（門扇角度）\n"
Q = "; arm['shut'] = str(getattr(self, 'phase', '')) in ('CLOSE', 'CONFIRM', 'READY', 'BIND')   # 只有強化學習對手會讀（門扇角度、夾爪是不是在合）\n"
for f, n in (('door_pick_ctrl.py', 2), ('door_pass_ctrl.py', 1), ('door_motm_grasp_ctrl.py', 1)):
    ed(f, [(P, "arm['leaf_phi'] = getattr(self, 'phi_now', None)" + Q, n)])
