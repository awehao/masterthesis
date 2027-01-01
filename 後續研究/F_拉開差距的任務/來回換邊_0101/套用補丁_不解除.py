"""加開關 YT_REL_PASS（秒，預設 0＝原行為）：行人還在走過來就不把控制交回導航。用法：套用補丁_不解除.py [目標檔]。Isaac 在跑時不要套。"""
import sys
p = sys.argv[1] if len(sys.argv) > 1 else '/home/howardchen/masterthesis/evaluation/yield_topo.py'
s = open(p, encoding='utf-8').read()
a = "FUT = None   "; assert s.count(a) == 1
s = s.replace(a, "REL_PASS, REL_MISS = _f('YT_REL_PASS', '0'), _f('YT_REL_MISS', '0.9')      # 01/01：>0：行人這麼多秒內會走到（車不動的話最近離 REL_MISS 以內）⇒ 先不交回導航；0＝原行為\n" + a)
a = "        if ok:\n            self.t_conf = None\n"; assert s.count(a) == 1
s = s.replace(a, "        if ok and self.active and REL_PASS > 0 and self._coming(q2):\n            ok = False                                                # 還在走過來 ⇒ 繼續讓，等他過去\n" + a)
a = "    def _release(self, t, X):\n"; assert s.count(a) == 1
s = s.replace(a, '''    def _coming(self, q):
        """車停在原地的話，REL_PASS 秒內有沒有行人會走到 REL_MISS 以內。"""
        for k in self.peds.G:
            r, v = k.x[:2] - q, k.x[2:]
            s2 = float(v @ v)
            if s2 < V_MIN ** 2:
                continue
            a = -float(r @ v) / s2
            if 0.0 < a < REL_PASS and float(np.linalg.norm(r + v * a)) < REL_MISS:
                return True
        return False

''' + a)
open(p, 'w', encoding='utf-8').write(s)
