"""消融：手臂作用時，全身求解不放障礙限制（WB_OBS_ROWS=0；預設 1＝原求解器）。2026-12-25。

對照的問題：「把避碰放進全身控制」有沒有用。拿掉的只有手臂作用模式（arm.mode='active'）求解時的障礙列
（家具最近點、行人、牆）；純導航（手臂保持）的求解、會車層、Shield、停止軌跡核對都照原樣。
做法同 holistic_qp.py：用子類別覆寫 solve，不改求解器本身（開門執行層會 deepcopy 求解器，子類別會正確綁定）。"""
import gmpc_wb_ramp as GR


class NoObsGMPC(GR.GMPC):
    n_drop = 0                                       # 拿掉障礙列的求解次數（記錄用）

    def solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=None, arm=None, xi_prev2=None, cost_ref=None, u0_rows=None):
        if arm is not None and arm.get('mode') == 'active':
            if obstacles:
                NoObsGMPC.n_drop += 1
            obstacles = None
        return GR.GMPC.solve(self, X_now, X_ref_win, xi_ref_win, xi_prev, obstacles=obstacles, arm=arm, xi_prev2=xi_prev2, cost_ref=cost_ref, u0_rows=u0_rows)


def wrap(mpc):
    if not isinstance(mpc, NoObsGMPC):
        if type(mpc) is not GR.GMPC:
            raise RuntimeError('WB_OBS_ROWS=0 只能用在原求解器（目前是 %s）' % type(mpc).__name__)
        mpc.__class__ = NoObsGMPC
    return mpc
