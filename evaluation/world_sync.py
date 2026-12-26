"""12/26 模擬加速（Howard「一次模擬都要超久」）：模擬世界和控制器的同步，快速模擬（motm_dry/stub_isaac_d2.py）與 Isaac 執行器（isaac_m8_house_d2.py）共用。
D2_WAIT_CTRL＝0（預設）時整個模組不作用，行為和原本一樣。

平常照速度上限跑，只在三個地方停下來等，讓先後順序和慢速時一樣：
  wait_seg      拍首：等控制器這一拍的命令段算完（原本時間到就當晚到、停車）
  wait_chain    安全鏈（監督轉送→平滑器→Shield→輪級防護）下一次取樣前：等上一拍的底盤提案走到輪級防護的輸入
  wait_release  取樣後：等放行的底盤命令（/cmd_vel）收到，再發下一步的狀態
另一半在控制伺服器（world_d2_node.py）：本拍新提案等收到放行再送，才不會搶在取樣前通過（否則底盤比控制器假設的早 5 步動）。

速度 rate()：出發前 D2_RTF_PRE；配速（D2_PACE，控制伺服器依模式要求）；開門第一段背景規劃中 D2_FS_RTF；監督節點背景計算中 D2_BUSY_RTF；其餘照上限。
背景計算沒有「等」，只有放慢，這樣它花掉的模擬時間和平常一樣。"""
import os
import time

import numpy as np

_E = lambda k_, d_: float(os.environ.get(k_, d_) or d_)               # noqa: E731
LIMIT_S = _E('D2_WAIT_CTRL', '0')
RTF_PRE, BUSY_RTF, FS_RTF = _E('D2_RTF_PRE', '0'), _E('D2_BUSY_RTF', '0'), _E('D2_FS_RTF', '0.35')
NPH = 5


def _tw(m):
    return np.array([m.linear.x, m.linear.y, m.angular.z])


def _no_cond():
    return False


def drain(ex, max_n=12):
    """把已到的 ROS 訊息處理完就回來（原本固定呼叫 4 次收訊息，沒訊息也各花 0.3 ms）。ex＝常駐的 SingleThreadedExecutor。"""
    from rclpy.executors import ConditionReachedException, ShutdownException, TimeoutException
    for _ in range(max_n):
        try:
            h, _e, _n = ex.wait_for_ready_callbacks(0.0, None, _no_cond)
        except (TimeoutException, ConditionReachedException, ShutdownException):
            return
        h()
        if h.exception() is not None:
            raise h.exception()


class WorldSync:
    def __init__(self, node, spin, n0, segs, stop):
        """spin(timeout_s)：收一則訊息；n0()：交權步或 None；segs()：已收到的命令段 [(起始步, …)]；stop()：不該再等（收尾、中止）。"""
        self.on, self.spin, self.n0, self.segs, self.stop = LIMIT_S > 0, spin, n0, segs, stop
        self.pace, self.busy, self.busy_fs, self.seg_off = 0.0, False, False, False
        self.g_n, self.g_v, self.g_miss, self.f_v, self.p_v, self.p_cnt, self.chain_to = 0, None, 0, None, None, 0, 0
        self.rel_n, self.rel_ph, self.rel_to, self.rel_cnt = -1, [], 0, [0] * NPH
        self.st = dict(limit_s=LIMIT_S, seg=[0, 0, 0.0, 0.0, 0], chain=[0, 0, 0.0, 0.0, 0], rel=[0, 0, 0.0, 0.0, 0], chain_modified=0, slow_steps={},
                       note='seg／chain／rel＝[次數, 有等的次數, 等待合計 ms, 最長 ms, 等不到的次數]')
        if self.on:
            from geometry_msgs.msg import Twist
            from std_msgs.msg import String
            node.create_subscription(Twist, '/cmd_vel_grasp', self._grasp, 20)      # 提案（控制伺服器）
            node.create_subscription(Twist, '/cmd_vel_nav', self._fwd, 20)          # 監督轉送
            node.create_subscription(Twist, '/cmd_vel_smoothed', self._pre, 20)     # Shield 輸出＝輪級防護輸入
            node.create_subscription(String, '/d2/busy', self._busy, 10)            # 監督節點有背景計算

    # ---- 收訊息
    def _busy(self, m):
        self.busy = m.data == '1'

    def _grasp(self, m):
        self.g_v = _tw(m); self.g_n += 1; self.f_v = None; self.chain_to = 0

    def _fwd(self, m):
        if self.g_v is not None and self.f_v is None and float(np.abs(_tw(m) - self.g_v).max()) <= 1e-9:
            self.f_v, self.p_cnt = self.g_v, 0

    def _pre(self, m):
        self.p_v = _tw(m); self.p_cnt += 1

    def ctl(self, w, c):
        """/d2/ctl 裡和速度、等待有關的三種；回傳 True＝已處理。"""
        if not self.on:
            return False
        if w == 'pace':
            self.pace = float(c.get('rtf') or 0.0)
        elif w == 'busy':
            self.busy_fs = bool(c.get('on'))
        elif w == 'seg_off':
            self.seg_off = True                                       # 之後不會再有新段
        else:
            return False
        return True

    def released(self, n):
        """收到 /cmd_vel 時呼叫（n＝目前步）。"""
        self.rel_n = n
        if self.n0() is not None:
            self.rel_ph = (self.rel_ph + [n % NPH])[-20:]; self.rel_cnt[(n - self.n0()) % NPH] += 1

    # ---- 等
    def _wait(self, key, done, limit_s):
        w_ = time.perf_counter(); ok = True
        while not done():
            if time.perf_counter() - w_ > limit_s or self.stop():
                ok = False; break
            self.spin(0.001)
        ms = (time.perf_counter() - w_) * 1e3; s_ = self.st[key]
        s_[0] += 1; s_[1] += int(ms > 1.0); s_[2] = round(s_[2] + ms, 3); s_[3] = round(max(s_[3], ms), 2); s_[4] += int(not ok)
        return ok

    def wait_seg(self, n):
        if self.on and not self.seg_off and not self.stop():
            self._wait('seg', lambda: self.seg_off or any(sg[0] == n for sg in self.segs()), LIMIT_S)

    def wait_chain(self, n):
        """下一次取樣前呼叫。走到＝輪級防護輸入等於最新提案，或轉送後又過了 3 筆仍不同（被 Shield 改寫 ⇒ 照改寫值）。
        連續 3 次等不到（控制器不再送提案）⇒ 先不等，直到再收到提案。"""
        n0 = self.n0()
        if not self.on or n0 is None or self.chain_to >= 3 or self.stop():
            return
        k = (n - n0) // NPH
        if k < 1:
            return

        def done():
            if self.g_v is None or self.g_n < k - self.g_miss:
                return False
            if self.p_v is not None and float(np.abs(self.p_v - self.g_v).max()) <= 2e-6:
                return True
            if self.f_v is not None and self.p_cnt >= 3:
                self.st['chain_modified'] += 1
                L_ = self.st.setdefault('modified_log', [])
                if len(L_) < 12 or self.st['chain_modified'] % 100 == 0:
                    L_.append([int(n), [round(float(x), 6) for x in self.g_v], None if self.p_v is None else [round(float(x), 6) for x in self.p_v]])
                return True
            return False
        if not self._wait('chain', done, 0.1):
            self.chain_to += 1
            self.g_miss = max(k - self.g_n, 0)                        # 有幾拍沒有提案（尾段）⇒ 之後照這個差數比

    def wait_release(self, n):
        """發這一步狀態之前呼叫：輪到放行的那一步，等它收到（最多 50 ms；連續 5 次等不到＝安全鏈停發 ⇒ 重新累積相位）。"""
        if not self.on or self.n0() is None or len(self.rel_ph) < 10 or n % NPH != max(set(self.rel_ph), key=self.rel_ph.count):
            return
        if self._wait('rel', lambda: self.rel_n == n, 0.05):
            self.rel_to = 0
        else:
            self.rel_to += 1
            if self.rel_to >= 5:
                self.rel_ph, self.rel_to = [], 0

    # ---- 速度
    def rate(self, rtf, post):
        r, why = (RTF_PRE, 'pre') if (not post and RTF_PRE > 0) else (rtf, None)
        for v, on, nm in ((self.pace, self.pace > 0, 'pace'), (FS_RTF, self.busy_fs, 'first_segment'), (BUSY_RTF, self.busy and BUSY_RTF > 0, 'busy')):
            if on and v < r:
                r, why = v, nm
        if why:
            self.st['slow_steps'][why] = self.st['slow_steps'].get(why, 0) + 1
        return r

    def report(self):
        return dict(self.st, rel_phase=self.rel_cnt)
