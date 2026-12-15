#!/usr/bin/env python3
"""最小 CMA-ES（Hansen 2016 教學版的標準參數；不依賴外部套件）。ask() 給一代候選、tell(候選, 成本) 更新；狀態可存成 JSON 接續。"""
import json
import math

import numpy as np


class CMAES:
    def __init__(self, x0, sigma0, lam=None, seed=0, lo=None, hi=None):
        self.n = n = len(x0)
        self.m = np.asarray(x0, float).copy()
        self.sigma = float(sigma0)
        self.lam = lam or 4 + int(3 * math.log(n))
        self.mu = self.lam // 2
        w = np.log(self.mu + 0.5) - np.log(np.arange(1, self.mu + 1))
        self.w = w / w.sum()
        self.mueff = 1.0 / float((self.w ** 2).sum())
        self.cc = (4 + self.mueff / n) / (n + 4 + 2 * self.mueff / n)
        self.cs = (self.mueff + 2) / (n + self.mueff + 5)
        self.c1 = 2 / ((n + 1.3) ** 2 + self.mueff)
        self.cmu = min(1 - self.c1, 2 * (self.mueff - 2 + 1 / self.mueff) / ((n + 2) ** 2 + self.mueff))
        self.damps = 1 + 2 * max(0.0, math.sqrt((self.mueff - 1) / (n + 1)) - 1) + self.cs
        self.chiN = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        self.pc, self.ps = np.zeros(n), np.zeros(n)
        self.C = np.eye(n)
        self.gen = 0
        self.rng = np.random.default_rng(seed)
        self.lo = None if lo is None else np.asarray(lo, float)
        self.hi = None if hi is None else np.asarray(hi, float)

    def _clip(self, x):
        if self.lo is not None:
            x = np.maximum(x, self.lo)
        if self.hi is not None:
            x = np.minimum(x, self.hi)
        return x

    def ask(self):
        d, B = np.linalg.eigh(self.C)
        D = np.sqrt(np.maximum(d, 1e-20))
        Z = self.rng.standard_normal((self.lam, self.n))
        Y = Z * D @ B.T
        return [self._clip(self.m + self.sigma * y) for y in Y]

    def tell(self, X, f):
        X = np.asarray(X, float)
        idx = np.argsort(np.asarray(f, float))
        Xs = X[idx[:self.mu]]
        m_old = self.m.copy()
        self.m = self.w @ Xs
        y = (self.m - m_old) / self.sigma
        d, B = np.linalg.eigh(self.C)
        Cinvsqrt = B @ np.diag(1 / np.sqrt(np.maximum(d, 1e-20))) @ B.T
        self.ps = (1 - self.cs) * self.ps + math.sqrt(self.cs * (2 - self.cs) * self.mueff) * (Cinvsqrt @ y)
        self.gen += 1
        hs = float(np.linalg.norm(self.ps)) / math.sqrt(1 - (1 - self.cs) ** (2 * self.gen)) < (1.4 + 2 / (self.n + 1)) * self.chiN
        self.pc = (1 - self.cc) * self.pc + (math.sqrt(self.cc * (2 - self.cc) * self.mueff) * y if hs else 0.0)
        Yk = (Xs - m_old) / self.sigma
        self.C = ((1 - self.c1 - self.cmu) * self.C + self.c1 * (np.outer(self.pc, self.pc) + (0 if hs else self.cc * (2 - self.cc)) * self.C)
                  + self.cmu * (Yk.T * self.w) @ Yk)
        self.sigma *= math.exp((self.cs / self.damps) * (float(np.linalg.norm(self.ps)) / self.chiN - 1))

    def state(self):
        return dict(m=self.m.tolist(), sigma=self.sigma, C=self.C.tolist(), pc=self.pc.tolist(), ps=self.ps.tolist(), gen=self.gen, lam=self.lam,
                    lo=None if self.lo is None else self.lo.tolist(), hi=None if self.hi is None else self.hi.tolist(), rng=self.rng.bit_generator.state)

    @classmethod
    def load(cls, st):
        o = cls(st['m'], st['sigma'], lam=st['lam'], lo=st.get('lo'), hi=st.get('hi'))
        o.C, o.pc, o.ps, o.gen = np.asarray(st['C'], float), np.asarray(st['pc'], float), np.asarray(st['ps'], float), int(st['gen'])
        o.rng.bit_generator.state = st['rng']
        return o


if __name__ == '__main__':                                            # 自我測試：旋轉橢球
    es = CMAES(np.ones(4) * 2, 0.5, seed=1)
    A = np.diag([1, 10, 100, 1000.0])
    for _ in range(60):
        X = es.ask()
        es.tell(X, [float(x @ A @ x) for x in X])
    print('m', np.round(es.m, 4), 'sigma', round(es.sigma, 5), 'gen', es.gen)
    es2 = CMAES.load(json.loads(json.dumps(es.state())))
    print('reload ok', np.allclose(es2.m, es.m))
