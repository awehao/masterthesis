"""里程誤差模型（12/27 凌晨；預設關）。模擬裡車子算自己走到哪是完美的，實機的輪子會打滑、陀螺儀會飄 ⇒ 用這個測「看一次就走過去」會偏多少。
設定 D2_ODO_ERR="前後比例,左右比例,轉角比例,拉回時間 s,抽樣編號[,開始時機]"（一倍標準差；0.01＝1%）：
  每趟抽一組固定的比例誤差，加上每走 1 m 標準差「比例」公尺的隨機走動；控制端拿到的底盤位置 qo 用有誤差的車身位移一步一步累加，
  再以時間常數慢慢拉回真值（＝地圖定位在修正；0＝不拉回）。開始時機：unbind＝開門放手之後（預設）、start＝一開始。
用法：o = from_env()（沒設定 ⇒ None）；每步 qo = o.step(真的底盤位置, 步長, 開始了沒)。相機看到的東西相對車身是真的，換到里程座標就跟著偏。"""
import math
import os

import numpy as np


class OdoErr:
    def __init__(self, sx, sy, sg, tau, seed, at='unbind'):
        self.cfg = dict(sx=sx, sy=sy, sg=sg, tau=tau, seed=seed, at=at)
        self.rng = np.random.default_rng(1000 + seed); self.e = self.rng.normal(0, 1, 3) * np.array([sx, sy, sg])
        self.on, self.q0, self.qo, self.n, self.log = at == 'start', None, None, 0, []

    def step(self, q, dt, begin=False, t=None):
        q = np.asarray(q, float)[:3]; self.on = self.on or bool(begin and self.cfg['at'] == 'unbind')
        if self.q0 is None or not self.on:
            self.q0, self.qo = q.copy(), q.copy(); return self.qo.copy()
        d = q - self.q0; d[2] = (d[2] + math.pi) % (2 * math.pi) - math.pi; h = self.q0[2] + d[2] / 2; self.q0 = q.copy()
        c, s = math.cos(h), math.sin(h); m = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]]) * (1.0 + self.e); v = float(np.hypot(d[0], d[1])) / dt   # 車身座標位移
        if v > 1e-3:
            m[:2] += self.rng.normal(0, 1, 2) * np.array([self.cfg['sx'], self.cfg['sy']]) * math.sqrt(v * dt)   # 每走 1 m 標準差 s 公尺
        h = self.qo[2] + m[2] / 2; c, s = math.cos(h), math.sin(h)
        self.qo = self.qo + np.array([c * m[0] - s * m[1], s * m[0] + c * m[1], m[2]])
        if self.cfg['tau'] > 0:
            e = q - self.qo; e[2] = (e[2] + math.pi) % (2 * math.pi) - math.pi; self.qo = self.qo + e * dt / self.cfg['tau']
        self.n += 1
        if t is not None and self.n % 5 == 0:
            self.log.append([round(float(t), 3), *[round(float(x), 5) for x in q], *[round(float(x), 5) for x in self.qo]])
        return self.qo.copy()

    def dump(self):
        return dict(cfg=self.cfg, e=[float(x) for x in self.e], log=self.log)


def from_env(name='D2_ODO_ERR'):
    v = [x for x in os.environ.get(name, '').split(',') if x]
    return None if len(v) < 5 else OdoErr(float(v[0]), float(v[1]), float(v[2]), float(v[3]), int(v[4]), v[5] if len(v) > 5 else 'unbind')
