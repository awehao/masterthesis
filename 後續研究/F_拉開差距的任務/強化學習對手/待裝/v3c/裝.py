"""強化學習對手：只改「手在等車到站位」那一小段（APPROACH、還沒開始往前伸）⇒ 底盤照走；其他時候「手的目標不動，底盤就停」照原本的規則。用法：裝.py <evaluation 資料夾>。
v3b（只在夾爪合的時候停）試了不對：手到定點後車還在動，5 mm 的合爪條件達不到（r8nav_A2 錯過）。"""
import ast, sys
D = sys.argv[1].rstrip('/') + '/'
def ed(f, a, b, n):
    s = open(D + f).read(); assert s.count(a) == n, (f, s.count(a)); s = s.replace(a, b); ast.parse(s); open(D + f, 'w').write(s); print(f, 'OK')
A = "arm['shut'] = str(getattr(self, 'phase', '')) in ('CLOSE', 'CONFIRM', 'READY', 'BIND')"
B = "arm['shut'] = False if getattr(self, 'phase', '') == 'APPROACH' and hasattr(self, '_t_line0') and self._t_line0 is None else None"
for f, n in (('door_pick_ctrl.py', 2), ('door_pass_ctrl.py', 1), ('door_motm_grasp_ctrl.py', 1)): ed(f, A, B, n)
