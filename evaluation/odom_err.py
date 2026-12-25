"""里程計誤差模型（12/25；ODOM_ERR 未設＝不作用，/odom 仍是模擬器真值）。

真車沒有真值：底盤只有輪子編碼器（麥克納姆輪側移會打滑）和 IMU。這裡把模擬器真值的每一步位移換成「量到的位移」再積分，
給 EKF、AMCL、導航用；Gazebo 本身、Shield、行人都不變。
  ODOM_ERR=wheel      只有輪子：前進、側移、轉向各有固定比例誤差（每趟隨機正負），加上和路程成比例的隨機滑移
  ODOM_ERR=wheel_imu  轉向改用 IMU 陀螺儀積分（D435i 內的 BMI055：雜訊密度 0.014 °/s/√Hz；開機靜止校正後殘留零偏）
參數（括號為預設）：ODOM_SX 前進比例誤差（0.02）、ODOM_SY 側移比例誤差（0.05，只會少算：輪子轉了但車沒走那麼多 ⇒ 量到的比實際多）、
  ODOM_SW 轉向比例誤差（0.03）、ODOM_K 隨機滑移（走 1 m 的標準差，0.02 m）、ODOM_KW 轉 1 rad 的標準差（0.02 rad）、ODOM_KDW 走 1 m 造成的轉向標準差（0.01 rad）、
  IMU_BIAS 殘留零偏（0.02 °/s）、IMU_ND 雜訊密度（0.014 °/s/√Hz）、IMU_SF 比例誤差（0.01）、ODOM_SEED（沒給就用 SEED_FIRST＝路線種子）。
隨機部分的寫法同里程計運動模型（Thrun、Burgard、Fox, Probabilistic Robotics 第 5 章：誤差變異數隨位移、轉角增加）；數值是取樣用的假設，不是本車量測值。
"""
import math
import os

import numpy as np


class OdomErr:
    def __init__(self, mode=None, seed=None):
        e = lambda k, d: float(os.environ.get(k, d))                   # noqa: E731
        self.mode = mode or os.environ.get('ODOM_ERR', '')
        self.rng = np.random.default_rng(int(seed if seed is not None else e('ODOM_SEED', os.environ.get('SEED_FIRST', 0))) + 7919)
        s = self.rng.choice([-1.0, 1.0], 3)
        self.sx, self.sy, self.sw = 1 + s[0] * e('ODOM_SX', 0.02), 1 + e('ODOM_SY', 0.05), 1 + s[1] * e('ODOM_SW', 0.03)
        self.k, self.kw, self.kdw = e('ODOM_K', 0.02), e('ODOM_KW', 0.02), e('ODOM_KDW', 0.01)
        self.bias, self.nd, self.sf = s[2] * math.radians(e('IMU_BIAS', 0.02)), math.radians(e('IMU_ND', 0.014)), 1 + self.rng.choice([-1.0, 1.0]) * e('IMU_SF', 0.01)
        self.last, self.est = None, None

    def step(self, t, x, y, yaw):
        """真值位姿 → (估計位姿 x, y, yaw, 估計體速度 vx, vy, wz)。第一筆＝真值（起點已知）。"""
        if self.last is None:
            self.last, self.est = (t, x, y, yaw), np.array([x, y, yaw], float)
            return (*self.est, 0.0, 0.0, 0.0)
        t0, x0, y0, a0 = self.last
        dt = max(t - t0, 1e-6)
        c, s = math.cos(a0), math.sin(a0)
        dx, dy, da = c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0), math.atan2(math.sin(yaw - a0), math.cos(yaw - a0))
        self.last = (t, x, y, yaw)
        d = math.hypot(dx, dy)
        n = self.rng.standard_normal(4)
        mx = dx * self.sx + self.k * math.sqrt(abs(dx)) * n[0]
        my = dy * self.sy + self.k * math.sqrt(abs(dy)) * n[1]
        if self.mode == 'wheel_imu':
            ma = da * self.sf + self.bias * dt + self.nd * math.sqrt(dt) * n[2]
        else:
            ma = da * self.sw + self.kw * math.sqrt(abs(da)) * n[2] + self.kdw * math.sqrt(d) * n[3]
        ce, se = math.cos(self.est[2] + 0.5 * ma), math.sin(self.est[2] + 0.5 * ma)
        self.est += (ce * mx - se * my, se * mx + ce * my, ma)
        return (*self.est, mx / dt, my / dt, ma / dt)
