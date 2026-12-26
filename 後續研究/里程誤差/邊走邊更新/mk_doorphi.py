"""光達修正里程開著（D2_LASER_ODO=1）、手抓著門把時：門開幾度改由手的位置算（手繞門軸轉了幾度，從抓住那一刻的量測值起算）。
原因：門角是量測值、車的位置是估計值，兩邊差幾毫米 ⇒ 控制器算出來的「底盤離門扇」「機殼離門把桿」跟著飄（la_A4 底盤離門扇 99.9 < 100 mm 中止、la_A10 機殼誤判）。
手和門把剛性相連，這兩個距離只由手臂關節決定，不該變；改用同一個來源後離線重算 6 趟，整段變化 ≤1 mm。放開門把就回到量測值。沒開光達修正 ⇒ 完全不變。
用法：python3 mk_doorphi.py <world_d2_node.py 輸入> <輸出>；mk.py 直接呼叫 patch()。"""
import sys
A = "        self.q, self.phi, self.fing = q_new, float(d[11]), (float(d[12]), float(d[13]))\n"
B = A + "        if LASER_ODO:\n            self.phi = self._phi_hand(q_new, self.phi)\n"
C = "    def phi_bound(self, q9):\n"
D = '''    def _phi_hand(self, q9, phi_m):
        """手抓著門把 ⇒ 門角＝抓住那一刻的量測值 − 手繞門軸轉過的角度（跟估計的底盤位置同一個來源）；沒抓著 ⇒ 量測值原樣回傳。"""
        held = self.bindinfo is not None or (getattr(self, 'door_bound_ack', None) is not None and not getattr(self, 'door_releasing2', False))
        if not held:
            self._phi_ref = None
            return phi_m
        h = K.fk(q9, 'link_tcp')[:2, 3]; a = math.atan2(h[1], h[0])
        if getattr(self, '_phi_ref', None) is None:
            self._phi_ref = (a, phi_m)
        return self._phi_ref[1] - ((a - self._phi_ref[0] + math.pi) % (2 * math.pi) - math.pi)

'''


def patch(s):
    assert s.count(A) == 1 and s.count(C) == 1; s = s.replace(A, B).replace(C, D + C); i = s.index('\nclass ')
    return s[:i] + "\nLASER_ODO = os.environ.get('D2_LASER_ODO', '0') == '1'\n" + s[i:]


if __name__ == '__main__':
    p, o = sys.argv[1:3]; s = patch(open(p, encoding='utf-8').read()); compile(s, p, 'exec'); open(o, 'w', encoding='utf-8').write(s)
