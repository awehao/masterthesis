"""回程關門夾門把時多伸 DC_DEEP 公尺（預設 0＝關）。第 1360 趟：里程差 5 mm，手指比把手中心淺 2.2 mm，只搭到邊緣沒夾牢；成功的 23 趟最淺 0.3 mm。Isaac 沒在跑時才裝。"""
import ast
P='/home/howardchen/masterthesis/evaluation/door_close_ctrl.py'; s=open(P).read()
if 'DC_DEEP' in s: raise SystemExit('已經裝過')
a="PHI_TOL = math.radians(float(os.environ.get('DC_PHI_TOL_DEG', '1.0')))\n"
b="        super().__init__(src, t0, app)\n        self.motm = None\n"
assert s.count(a)==1 and s.count(b)==1
s=s.replace(a,a+"DEEP = float(os.environ.get('DC_DEEP', '0'))                         # 12/30（預設 0＝關）：夾門把多伸這麼多公尺，里程差幾毫米時手指才不會只搭到把手邊緣（第 1360 趟）\n")
s=s.replace(b,"        if DEEP != 0.0:\n            Td_ = np.asarray(app['T_grasp'], float).copy(); Td_[:3, 3] += DEEP * Td_[:3, 2]; app['T_grasp'] = Td_.tolist()\n"+b)
ast.parse(s); open(P,'w').write(s); print('裝好')
