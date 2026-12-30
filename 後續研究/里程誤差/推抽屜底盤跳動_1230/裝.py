"""推抽屜時，固定的牆和家具（static）不進底盤避障：DR_PUSH_NOSTATIC=1（預設 0＝關）。行人照樣避；離家具的距離由全身距離檢查把關（跟關門共轉那段一樣的作法）。"""
import ast
P='/home/howardchen/masterthesis/evaluation/door_drawer_ctrl.py'; s=open(P).read()
if 'DR_PUSH_NOSTATIC' in s: raise SystemExit('已經裝過')
a="PUSH_TO_S = 3.0\n"; b="""        obs = G.MovingGraspCtrl.nav_window(self, q, qp)[2]
        if obs is None:
            return None, 'nav_obstacles_stale'
        pp, tau0 = self.pp"""
assert s.count(a)==1 and s.count(b)==1
s=s.replace(a,a+"PUSH_NOSTATIC = os.environ.get('DR_PUSH_NOSTATIC', '0') == '1'        # 12/30（預設關）：快推完時導航目標換成下一站 ⇒ 櫃子不再因為「離目標近」被略過，底盤一拍內被避障推開 5–15 cm/s、手撞上關好的抽屜（1353、1380：85–108 N）\n")
s=s.replace(b,b.replace("        pp, tau0","        if PUSH_NOSTATIC:\n            obs = [o_ for o_ in obs if not o_.get('static')]\n        pp, tau0"))
ast.parse(s); open(P,'w').write(s); print('裝好')
