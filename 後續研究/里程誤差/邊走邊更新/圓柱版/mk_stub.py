# 快速模擬副本：里程誤差（控制端看到的底盤位置＝真的位置加上會累積的偏差）、機身相機
f='/tmp/claude-1000/s/234175212920/scratchpad/live/stub_isaac_d2.py'; s=open(f,encoding='utf-8').read()
def rep(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a[:90]); s=s.replace(a,b)
a="Kc = np.array([[465.6028747558594"; i=s.index(a); j=s.index('\n',i)+1
s=s[:j]+'''# 12/26 深夜 里程誤差：STUB_ODO="前後比例,左右比例,轉角比例,拉回時間 s,抽樣編號[,開始時機]"（一倍標準差；0.01＝1%）。控制端拿到的底盤位置 qo 用「有誤差的車身速度」積分，
#   再以時間常數慢慢拉回真值（＝地圖定位在修正；0＝不拉回）。相機看到的東西相對車身是真的 ⇒ 換到里程座標就跟著偏。開始時機：unbind＝開門放手之後（預設）、start＝一開始。空＝關＝原行為
_odo = [x_ for x_ in os.environ.get('STUB_ODO', '').split(',') if x_]
ODO = None if len(_odo) < 5 else dict(sx=float(_odo[0]), sy=float(_odo[1]), sg=float(_odo[2]), tau=float(_odo[3]), seed=int(_odo[4]), at=_odo[5] if len(_odo) > 5 else 'unbind')
BASECAM_STUB = os.environ.get('STUB_BASECAM', '0') == '1'            # 機身相機也量圓柱（同 Isaac：車頭前緣、朝前；2.5 Hz）
T_BC = np.array([[0.0, 0.0, 1.0, 0.2606], [-1.0, 0.0, 0.0, 0.0325], [0.0, -1.0, 0.0, 0.3625], [0.0, 0.0, 0.0, 1.0]])   # 機身相機光學座標（底盤地面座標；自 Isaac 紀錄反推）
'''+s[j:]
rep("        self.phi, self.t, self.n = (phi0 if PHI_START is None else PHI_START), 0.0, 0\n","        self.phi, self.t, self.n = (phi0 if PHI_START is None else PHI_START), 0.0, 0\n        self.qo, self.odo_on, self.odo_log = self.q[:3].copy(), bool(ODO and ODO['at'] == 'start'), []\n        if ODO:\n            self.odo_rng = np.random.default_rng(1000 + ODO['seed']); self.odo_e = self.odo_rng.normal(0, 1, 3) * np.array([ODO['sx'], ODO['sy'], ODO['sg']])\n")
# 方法：控制端的底盤位置、把世界的東西換到里程座標
a="    def cyl_obs(self):\n"; assert s.count(a)==1
s=s.replace(a,'''    def bo(self):
        """控制端看到的底盤位置（沒開里程誤差＝真值）。"""
        return self.qo if ODO else self.q[:3]

    def odo_step(self, tw):
        """里程誤差：真的車身速度 tw 乘上比例誤差、加隨機走動後積分；慢慢拉回真值。"""
        if not self.odo_on:
            self.qo = self.q[:3].copy(); return
        v_ = float(np.hypot(tw[0], tw[1])); m_ = np.asarray(tw, float) * (1.0 + self.odo_e)
        if v_ > 1e-6:
            m_[:2] += self.odo_rng.normal(0, 1, 2) * np.array([ODO['sx'], ODO['sy']]) * math.sqrt(v_ / PHYS)   # 每走 1 m 標準差 s 公尺
        c_, s_ = math.cos(self.qo[2]), math.sin(self.qo[2])
        self.qo = self.qo + PHYS * np.array([c_ * m_[0] - s_ * m_[1], s_ * m_[0] + c_ * m_[1], m_[2]])
        if ODO['tau'] > 0:
            self.qo = self.qo + (self.q[:3] - self.qo) * PHYS / ODO['tau']

    def T_ow(self):
        """世界 → 里程座標。"""
        return T3(self.bo()) @ np.linalg.inv(T3(self.q[:3]))

    def cyl_seen_base(self):
        """機身相機看不看得到圓柱（中心＋上下緣都在畫面內、深度 0.28–4 m；手臂擋住不算）。"""
        Ti = np.linalg.inv(T3(self.q[:3]) @ T_BC)
        for dz in (0.0, CYL_H / 2 - 0.01, -CYL_H / 2 + 0.01):
            pc = (Ti @ np.r_[self.cyl_p + np.array([0, 0, dz]), 1.0])[:3]
            if pc[2] < 0.28 or pc[2] > 4.0:
                return False
            u, v = (Kc @ (pc / pc[2]))[:2]
            if not (5 < u < 635 and 5 < v < 475):
                return False
        return self.cyl_att is None and not self.in_bin

'''+a)
# 觀測裡的底盤位置
rep("data = [float(self.cyl_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.q[:3]]]","data = [float(self.cyl_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()]]",2)
a="""        data.append(self.t)
        self.p_cyl.publish(Float64MultiArray(data=data))

    def mk_obs(self):"""; assert s.count(a)==1
s=s.replace(a,"""        data.append(self.t)
        zc_ = float((Ti @ np.r_[self.cyl_p, 1.0])[2])
        self.p_cyl.publish(Float64MultiArray(data=data + [float('nan'), 0.0, zc_]))   # 第 11 欄偏航（圓柱沒有）、第 12 欄相機（0 手腕、1 機身）、第 13 欄相機到物體的深度
        if BASECAM_STUB and self.cyl_seq % 2 == 0 and self.cyl_seen_base():
            pb_ = (np.linalg.inv(T3(self.q[:3])) @ np.r_[self.cyl_p + rng.normal(0, 1e-3, 3), 1.0])[:3]
            zb_ = float((np.linalg.inv(T3(self.q[:3]) @ T_BC) @ np.r_[self.cyl_p, 1.0])[2])
            self.p_cyl.publish(Float64MultiArray(data=[float(self.cyl_seq), self.t, 1.0, *[float(x) for x in self.bo()], *[float(x) for x in pb_], self.t, float('nan'), 1.0, zb_]))

    def mk_obs(self):""")
rep("data = [float(self.hdl_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.q[:3]]]","data = [float(self.hdl_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()]]")
rep("data += ([float(DRS.POSE[0]) + rng.normal(0, 0.002), float(DRS.POSE[1]) + rng.normal(0, 0.002), DRS.YAW + rng.normal(0, math.radians(0.3))] if ok else [float('nan')] * 3)",
    "Td_ = self.T_ow() @ T3([float(DRS.POSE[0]), float(DRS.POSE[1]), DRS.YAW])       # 抽屜位姿換到里程座標（沒開里程誤差＝原值）\n        data += ([float(Td_[0, 3]) + rng.normal(0, 0.002), float(Td_[1, 3]) + rng.normal(0, 0.002), math.atan2(Td_[1, 0], Td_[0, 0]) + rng.normal(0, math.radians(0.3))] if ok else [float('nan')] * 3)")
rep("data = [float(self.leaf_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.q[:3]], (self.phi + rng.normal(0, math.radians(0.3))) if ok else float('nan')]",
    "data = [float(self.leaf_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()], (self.phi - (float(self.bo()[2]) - float(self.q[2])) + rng.normal(0, math.radians(0.3))) if ok else float('nan')]")
rep("data = [float(self.obs_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.q[:3]]]","data = [float(self.obs_seq), self.t, 1.0 if ok else 0.0, *[float(x) for x in self.bo()]]")
# 送給控制端的狀態
rep("self.p_d2.publish(Float64MultiArray(data=[float(n), self.t, *[float(x) for x in self.q], ","self.p_d2.publish(Float64MultiArray(data=[float(n), self.t, *[float(x) for x in np.r_[self.bo(), self.q[3:]]], ")
rep("m.pose.pose.position.x, m.pose.pose.position.y = float(self.q[0]), float(self.q[1])","qo_ = self.bo(); m.pose.pose.position.x, m.pose.pose.position.y = float(qo_[0]), float(qo_[1])")
rep("m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(self.q[2] / 2), math.sin(self.q[2] / 2)","m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(qo_[2] / 2), math.sin(qo_[2] / 2)")
rep("self.p_truth.publish(Float64MultiArray(data=[self.t, *[float(x) for x in self.q], ","self.p_truth.publish(Float64MultiArray(data=[self.t, *[float(x) for x in np.r_[self.bo(), self.q[3:]]], ")
# 積分
a="            self.q[:3] += PHYS * np.array([cs * tw[0] - sn * tw[1], sn * tw[0] + cs * tw[1], tw[2]])\n"; assert s.count(a)==1
s=s.replace(a,a+"            if ODO:\n                self.odo_step(tw)\n                if self.n % 5 == 0:\n                    self.odo_log.append([round(self.t, 3), *[round(float(x_), 5) for x_ in self.q[:3]], *[round(float(x_), 5) for x_ in self.qo]])\n")
rep("            self.bind = 'released'                                    # 放手：門角不再跟手（保持當下）\n","            self.bind = 'released'                                    # 放手：門角不再跟手（保持當下）\n            if ODO and ODO['at'] == 'unbind':\n                self.odo_on = True\n")
rep("json.dump(dict(bin_objs=self.bin_objs, ","json.dump(dict(odo=dict(cfg=ODO, e=[float(x_) for x_ in self.odo_e], log=self.odo_log) if ODO else None, bin_objs=self.bin_objs, ")
open(f,'w',encoding='utf-8').write(s); compile(s,f,'exec'); print('ok')
