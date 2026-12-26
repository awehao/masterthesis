# 控制器副本：正式檔＋邊走邊更新（抓取點、底盤停位、照導航的抓取底盤位一起慢慢平移）
f='/tmp/claude-1000/s/234175212920/scratchpad/live/door_pick_ctrl.py'; s=open('/home/howardchen/masterthesis/evaluation/door_pick_ctrl.py',encoding='utf-8').read()
g=open('/tmp/claude-1000/s/234175212920/scratchpad/live/mk_sup.py',encoding='utf-8').read()
a="REF_VTOP = float(os.environ.get('PICK_REF_VTOP', '0.30'))"; assert s.count(a)==1; i=s.index(a); j=s.index('\n',i)+1
s=s[:j]+"UPD_V = float(os.environ.get('PICK_UPD_V', '0.04'))                     # 邊走邊更新：抓取點與底盤停位一起平移的速度上限（m/s）；沒有收到更新 ⇒ 不作用\n"+s[j:]
i0=g.index("    def retarget(self, u):"); i1=g.index("'''+a)",i0); body=g[i0:i1]
a="    def _solve(self, q):\n"; i=s.index(a,s.index('class TablePickCtrl')); s=s[:i]+body+s[i:]
a="        if self.n_step % NPH == 0 and self.phase == 'RETURN' and self.stop is None and not self.done:"; assert s.count(a)==1
s=s.replace(a,"        if self.n_step % NPH == 0 and getattr(self, '_rt_g', None) is not None:\n            self._rt_step()                                           # 邊走邊更新抓取點（沒收到更新 ⇒ 不執行）\n"+a)
compile(s,f,'exec'); open(f,'w',encoding='utf-8').write(s); print('ctrl ok')
