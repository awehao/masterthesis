#!/usr/bin/env python3
"""W2 全身控制消融的兩個新開關（預設關閉、預設行為逐位元不變）；W1 批次（含補成功趟）結束後才套用，因為改的檔在每趟凍結清單內。
  W2_DIRECT=1：手臂改「直接積分」模型——bottle_s0_ctrl.make_cfg 回傳 α→1−1e−6（關節每物理步即跟上設定點）、偏置恆為 0 的模型
               （任何 cfg.arm_model.bias＝… 寫入都被歸零：門把觀測、離開段錨定、抓持承接都不再改它）。在途命令前推不變。
               搭配 GRASP_BIAS_OBS=0 DR_AIM_K=0（計畫 E：direct_rate_fixed_model_no_tcp_integral）。
  W2_N=k   ：共用全身求解器（door_motm_grasp_ctrl.shared_mpc）預測步數改 k；solve 外包一層，把長度 XO.N+1／XO.N 的參考序列
               （X_ref_win、xi_ref_win、arm 內 T_seq、q_post 等）截成 k+1／k。計畫 F：wb_horizon_1 用 W2_N=1。
用法：python3 evaluation/patches/apply_w2_switches.py [--check]   （--check 只檢查是否已套用）"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TAG = 'W2_DIRECT'

P1 = os.path.join(HERE, 'bottle_s0_ctrl.py')
OLD1 = """def make_cfg(ident):
    am = S.ArmSetpointModel(alpha=np.asarray(ident['alpha'], float), bias=np.asarray(ident['bias_rad'], float), phys_dt=ident['phys_dt_measured_s'])
"""
NEW1 = """W2_DIRECT = os.environ.get('W2_DIRECT', '0') == '1'                    # W2 消融 E：直接積分模型（預設關；apply_w2_switches.py）


class _DirectRateModel(S.ArmSetpointModel):
    \"\"\"W2 消融 E：關節每物理步即跟上設定點（α→1）、偏置恆 0；任何 bias 寫入一律歸零（觀測、錨定、承接都不改它）。\"\"\"
    def __setattr__(self, k, v):
        if k == 'bias':
            v = np.zeros(np.asarray(v, float).shape)
        object.__setattr__(self, k, v)


def make_cfg(ident):
    if W2_DIRECT:
        am = _DirectRateModel(alpha=np.full(S.NS, 1.0 - 1e-6), bias=np.zeros(S.NS), phys_dt=ident['phys_dt_measured_s'])
    else:
        am = S.ArmSetpointModel(alpha=np.asarray(ident['alpha'], float), bias=np.asarray(ident['bias_rad'], float), phys_dt=ident['phys_dt_measured_s'])
"""

P2 = os.path.join(HERE, 'door_motm_grasp_ctrl.py')
OLD2 = """            self.mpc = XO.GR.GMPC(rc)
            self.wg_log = []
        return self.mpc
"""
NEW2 = """            w2n = int(os.environ.get('W2_N', '0'))                    # W2 消融 F：預測步數（預設 0＝沿用導航設定；apply_w2_switches.py）
            if w2n > 0:
                rc.N = w2n
            self.mpc = XO.GR.GMPC(rc)
            if w2n > 0:
                L_, solve_ = int(XO.N), self.mpc.solve

                def _solve_h(*a, _s=solve_, _n=w2n, _L=L_, **kw):
                    for k_ in ('X_ref_win', 'xi_ref_win'):
                        if kw.get(k_) is not None and len(kw[k_]) == _L + 1:
                            kw[k_] = np.asarray(kw[k_])[:_n + 1]
                    if kw.get('arm') is not None:
                        arm_ = dict(kw['arm'])
                        for k_, v_ in list(arm_.items()):
                            if isinstance(v_, np.ndarray) and v_.ndim >= 1 and v_.shape[0] in (_L, _L + 1):
                                arm_[k_] = v_[:_n + 1] if v_.shape[0] == _L + 1 else v_[:_n]
                        kw['arm'] = arm_
                    return _s(*a, **kw)
                self.mpc.solve = _solve_h
            self.wg_log = []
        return self.mpc
"""


def main():
    ok = True
    for p, old, new in ((P1, OLD1, NEW1), (P2, OLD2, NEW2)):
        s = open(p, encoding='utf-8').read()
        if new in s:
            print('已套用', os.path.basename(p))
            continue
        if '--check' in sys.argv:
            print('未套用', os.path.basename(p)); ok = False
            continue
        if s.count(old) != 1:
            print('找不到唯一錨點，未改', os.path.basename(p)); ok = False
            continue
        open(p, 'w', encoding='utf-8').write(s.replace(old, new))
        print('套用', os.path.basename(p))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
