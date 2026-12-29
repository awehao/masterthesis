"""把滑軌定位裝進 evaluation/（批次跑完才裝）。用法：裝.py [目的資料夾，預設 evaluation]；重複跑不會重複改。開關 LASER_LINE=1，預設關＝原行為。"""
import os, sys, shutil
H=os.path.dirname(os.path.abspath(__file__)); M='/home/howardchen/masterthesis/'; D=sys.argv[1] if len(sys.argv)>1 else M+'evaluation'
def edit(f,ab):
    p=os.path.join(D,f); s=open(p).read()
    if 'LASER_LINE' in s: print('已裝過',f); return
    for a,b in ab:
        assert s.count(a)==1,(f,s.count(a),a[:80]); s=s.replace(a,b)
    open(p,'w').write(s); print('裝好',f)
shutil.copy(H+'/odo_laser.py',os.path.join(D,'odo_laser.py')); print('裝好 odo_laser.py')
edit('isaac_m8_house_d2.py',[
 ("if (bound and not released and not dr_bound) else None} if hasattr(ODO, 'scan') else {})), q[3:]]",
  "if ((bound and not released and not dr_bound) or (dr_bound and _ODL.LaserOdo.LINE and getattr(node, '_dr_pose_set', False))) else None, 'line': np.asarray(DRS_.PULL, float)[:2] if (dr_bound and _ODL.LaserOdo.LINE and getattr(node, '_dr_pose_set', False)) else None} if hasattr(ODO, 'scan') else {})), q[3:]]"),
 ("# 手抓著門把／抽屜把手：光達修正先不補","# 手抓著門把／抽屜把手：光達修正先不補（抽屜：LASER_LINE=1 ⇒ 用滑軌定位，方向用視覺估的）")])
edit('motm_dry/stub_isaac_d2.py',[
 ("LASER.hold = isinstance(self.bind, dict) or self.dr_att is not None; self.ql = LASER.step(self.qo, PHYS, hand=K.fk(np.r_[0.0, 0.0, 0.0, self.q[3:9]], 'link_tcp')[:2, 3] if isinstance(self.bind, dict) else None)",
  "ln_ = LASER.LINE and self.dr_att is not None; LASER.hold = isinstance(self.bind, dict) or self.dr_att is not None; self.ql = LASER.step(self.qo, PHYS, hand=K.fk(np.r_[0.0, 0.0, 0.0, self.q[3:9]], 'link_tcp')[:2, 3] if (isinstance(self.bind, dict) or ln_) else None, line=np.asarray(DRS.PULL, float)[:2] if ln_ else None)   # LASER_LINE：抓著抽屜時用滑軌定位"),
 ("                if LASER is not None:\n                    ln_ = ",
  "                if ARC_PHYS and DRAWER and self.dr_att is not None:      # 12/30：抽屜只會沿滑軌動 ⇒ 手的左右位置真的不會變，把真的底盤推回去（替身原本沒有這個限制，里程有誤差時看不出拉抽屜的問題）；里程計也量得到這一小段\n                    p_ = K.fk(self.q, 'link_tcp')[:2, 3]; u_ = np.asarray(DRS.PULL, float)[:2]; n_ = np.array([-u_[1], u_[0]]) / np.hypot(*u_)\n                    if getattr(self, '_ln0', None) is None: self._ln0 = float(p_ @ n_)\n                    dv_ = -(float(p_ @ n_) - self._ln0) * n_; self.q[:2] += dv_; c1, s1 = math.cos(self.qo[2] - self.q[2]), math.sin(self.qo[2] - self.q[2]); self.qo[:2] += np.array([c1 * dv_[0] - s1 * dv_[1], s1 * dv_[0] + c1 * dv_[1]])\n                else:\n                    self._ln0 = None\n                if LASER is not None:\n                    ln_ = ")])
