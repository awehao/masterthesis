"""強化學習對手：底盤什麼時候停，改成開關。RL_STOP_RULE=close ⇒ 只在夾爪合的時候停（v3b）；沒設 ⇒ 只有「手在等車到站位」時照走（v3c）。用法：裝.py <evaluation 資料夾>"""
import ast, sys
D = sys.argv[1].rstrip('/') + '/'
A = "arm['shut'] = False if getattr(self, 'phase', '') == 'APPROACH'"
B = "arm['shut'] = (str(getattr(self, 'phase', '')) in ('CLOSE', 'CONFIRM', 'READY', 'BIND')) if os.environ.get('RL_STOP_RULE', '') == 'close' else False if getattr(self, 'phase', '') == 'APPROACH'"
for f, n in (('door_pick_ctrl.py', 2), ('door_pass_ctrl.py', 1), ('door_motm_grasp_ctrl.py', 1)):
    s = open(D + f).read(); assert s.count(A) == n and '\nimport' in s, (f, s.count(A)); assert any(isinstance(x, ast.Import) and 'os' in [a.name for a in x.names] for x in ast.parse(s).body), f
    s = s.replace(A, B); ast.parse(s); open(D + f, 'w').write(s); print(f, 'OK')
