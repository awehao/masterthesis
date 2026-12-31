"""加開關 YT_HOLD_SIDE（預設 0＝原行為）。等第二次比較跑完才套用：python3 套用補丁.py [目標檔]"""
import sys
p = sys.argv[1] if len(sys.argv) > 1 else '/home/howardchen/masterthesis/evaluation/yield_topo.py'
s = open(p, encoding='utf-8').read()
A = "FUT = None                                                            # 只給離線測試台"
assert s.count(A) == 1
s = s.replace(A, "HOLD_SIDE = os.environ.get('YT_HOLD_SIDE', '0') == '1'                # 01/01：走法在前瞻時間內還沒經過他（在等、在退）時，「不換邊」的優惠照樣算在指定的那一側（原本這時沒有優惠 ⇒ 來回換邊）；預設關\n" + A)
A = "            same = any(i in self.sig for i in g) and all(self.sig.get(i, s) == s for i, s in g.items())\n"
assert s.count(A) == 1
s = s.replace(A, "            h = {**ga, **g} if HOLD_SIDE else g\n            same = any(i in self.sig for i in h) and all(self.sig.get(i, s) == s for i, s in h.items())\n")
A = "        for g, (J, S, L) in zip(sigs, R):\n"
assert s.count(A) == 1
s = s.replace(A, "        for ga, (J, S, L) in zip(sigs, R):\n").replace("            g = self._sides(ctx.W[S, L], cf)                          #", "            g = self._sides(ctx.W[S, L], cf)                          #")
open(p, 'w', encoding='utf-8').write(s)
