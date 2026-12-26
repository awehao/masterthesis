# build the clean final controller from ctrl_v6: drop ideas that were tried and not used
import re
S='/tmp/claude-1000/s/234175212920/scratchpad'; f=open(S+'/new_reach/ctrl_v6.py',encoding='utf-8').read()
def cut(a, b=''):
    global f
    assert f.count(a)==1, (f.count(a), a[:90]); f=f.replace(a,b)
cut("import sys\n")
cut([l for l in f.split('\n') if l.startswith('AIM_OUT = ')][0]+'\n')
l=[l for l in f.split('\n') if l.startswith('CLOSE_VHOLD = ')][0]
cut(l, "CLOSE_VHOLD = int(os.environ.get('PICK_CLOSE_VHOLD', '0'))            # 12/26 晚（預設關）：夾圓柱從合爪到確認夾住，車速上限固定在合爪那一刻的車速（只准維持或變慢；2＝開）。Isaac 第 666、638 趟：車在站位停住等手，一合爪就 0→0.08 m/s 開走，手臂跟不上（18 mm），圓柱從指尖滑掉")
cut("""            if CLOSE_VHOLD == 1:                                      # 1＝只准越來越慢（格局 B 種子 2：車本來就在減速 ⇒ 上限一路被往下鎖、0.3 s 內煞停，手多伸 18 mm 沒夾到）；2＝固定在合爪那一刻的車速
                self._vh = min(getattr(self, '_vh', v_), v_)
""")
cut("vc_ = min(vc_, max(self._vh, CLOSE_VMIN))", "vc_ = min(vc_, max(getattr(self, '_vh', v_), CLOSE_VMIN))   # 試過「只准越來越慢」：車本來就在減速 ⇒ 上限一路被往下鎖、0.3 s 內煞停，手多伸 18 mm 沒夾到 ⇒ 不用")
cut("""                if AIM_OUT > 0.0 and self.flow and fy_ is None:
                    z_ = self.T_grasp[:3, 2]; o_ = float(self.aim_off @ z_)
                    if o_ < -AIM_OUT:
                        self.aim_off = self.aim_off + (-AIM_OUT - o_) * z_
""")
cut("""        for m_ in ('b_weight.weights', 'weights'):                   # 12/26 晚：告訴權重層「手已經在抓取線上／合爪中」（B_W_POLICY 的 grasp_* 組用；沒設＝不影響）
            m_ = sys.modules.get(m_)
            if m_ is not None and hasattr(m_, 'CTX'):
                m_.CTX['fine'] = self.phase in ('CLOSE', 'CONFIRM') or (self.phase == 'APPROACH' and getattr(self, '_t_line0', None) is not None)
""")
cut("        if CLOSE_VHOLD and self.phase in ('CLOSE', 'CONFIRM'):        # 合爪期間不加速：上限＝合爪開始以來最慢的命令車速", "        if CLOSE_VHOLD and self.phase in ('CLOSE', 'CONFIRM'):        # 合爪期間不加速：上限＝合爪那一刻的命令車速")
open(S+'/final/door_pick_ctrl.py','w',encoding='utf-8').write(f)
