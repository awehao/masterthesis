"""全域路徑換邊的耐心（12/25；只在離線對照台試過，選項 -pk205；48 條開發路線沒有好處，沒有接進導航節點）。

問題：規劃器每秒重算一次，把行人當成靜物 ⇒ 行人短暫擋住通道，路徑就換到另一邊、或改成繞一大圈，一兩秒後又換回來。
      會車層剛讓開、路徑又跳走，車就來回擺、多走路（離線對照台：時間差與路長差的相關 0.97）。
做法：新路徑跟手上這條差很多（最遠處差 > DEV）時先沿用手上這條；規劃器持續提出 T_SAME 秒（新路徑沒有比較長）
      或 T_LONG 秒（長出 LONGER 公尺以上）才換。差不多的新路徑每次都收；目標變了、車已離開舊路徑 ⇒ 立刻換。
      只決定「收不收這條路徑」，不改路徑內容、規劃器、GMPC、CBF、Shield。
同類做法：Nav2 行為樹的 PathLongerOnApproach（新路徑明顯變長時先等，讓動態障礙離開）。
"""
import os

import numpy as np

T_SAME = float(os.environ.get('PK_T_SAME', '2.0'))
T_LONG = float(os.environ.get('PK_T_LONG', '5.0'))
LONGER = float(os.environ.get('PK_LONGER', '1.5'))
DEV = float(os.environ.get('PK_DEV', '0.8'))
OFF = float(os.environ.get('PK_OFF', '1.5'))


class PathKeep:
    def __init__(self):
        self.A, self.t0, self.n_hold, self.n_take = None, None, 0, 0

    @staticmethod
    def _len(P):
        return float(np.hypot(*np.diff(P, axis=0).T).sum())

    def take(self, t, p, B):
        """t：秒；p：機器人位置；B：新路徑 [[x, y], …]。回 True＝收下（同時記成手上這條），False＝先沿用舊的。"""
        B = np.asarray(B, float).reshape(-1, 2)
        if len(B) < 2:
            return True
        ok = True
        if self.A is not None and np.hypot(*(self.A[-1] - B[-1])) < 0.3:
            i = int(np.argmin(np.hypot(self.A[:, 0] - p[0], self.A[:, 1] - p[1])))
            A = self.A[i:]
            if len(A) >= 2 and np.hypot(*(A[0] - np.asarray(p[:2], float))) < OFF:
                b = B[::4]
                d = np.sqrt(((b[:, None, :] - np.vstack([A[::4], A[-1:]])[None, :, :]) ** 2).sum(2)).min(1).max()
                if d > DEV:
                    self.t0 = t if self.t0 is None else self.t0
                    ok = t - self.t0 >= (T_LONG if self._len(B) > self._len(A) + LONGER else T_SAME) - 1e-6
        if ok:
            self.n_take += self.t0 is not None
            self.A, self.t0 = B, None
        else:
            self.n_hold += 1
        return ok
