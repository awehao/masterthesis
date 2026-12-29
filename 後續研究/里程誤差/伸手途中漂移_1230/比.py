"""從看到到抓住，光達修正的位置漂多少；比幾種「關鍵影格怎麼放」的做法（離線重播 40 趟沒加誤差的真實軌跡與光達，輪子加假設誤差、每道光達加 1.5 cm 雜訊）。
想法：每張關鍵影格是用「那一張掃描」的估計放上去的，那一張自己就有 1–3 mm 的隨機誤差，之後對到它的都跟著偏 ⇒ 改用最近幾張平均的位置放，或放密一點讓誤差互相抵消。
12/30 看結果前定：看圓柱（抓前 14 秒 → 抓住）和抽屜把手（算出把手位置 → 抓住）平面漂移的標準差、超過 5 mm 的趟數、每張掃描耗時。第二批（12/30 06:50，跑之前定）：直接對到更遠（3 m）、更多張舊影格，少一點一張接一張；圓柱超過 5 mm 的組數要減半（80 組 18→9 以下）而且抽屜沒變差才採用，採用前再換一批亂數確認。用法：比.py <趟數> <每趟抽幾組> <做法…>"""
import sys, os, json, math, time, numpy as np
from multiprocessing import Pool
H = os.path.dirname(os.path.abspath(__file__)); M = '/home/howardchen/masterthesis/'; sys.path[:0] = [M + 'evaluation', H + '/../回程接回去程_1230']
os.environ['LASER_OLD'] = '1'
import odo_err, scan_odo as SO, 離線 as O


def T_(p): c, s = math.cos(p[2]), math.sin(p[2]); return np.array([[c, -s, p[0]], [s, c, p[1]], [0, 0, 1.]])


class Avg(SO.ScanOdo):
    """放關鍵影格時，位置用最近 M 張的平均修正量（以車子所在處換算）。"""
    M = 5

    def step(self, qo, r):
        self._qo = np.asarray(qo, float)[:3].copy(); self._ins = None; q = super().step(qo, r); self._B = getattr(self, '_B', []) + [(self._qo, q.copy())]; self._B = self._B[-self.M:]
        if self._ins is not None: self._put(*self._ins)
        return q

    def qavg(self):
        W = T_(self._qo); E = []
        for a, b in self._B: X = T_(b) @ np.linalg.inv(T_(a)) @ W; E.append([X[0, 2], X[1, 2], self._B[-1][1][2] + SO._w(math.atan2(X[1, 0], X[0, 0]) - self._B[-1][1][2])])
        return np.mean(E, 0)

    def add_kf(self, P, ok):
        if not self.kf: return super().add_kf(P, ok)
        self._ins = (P, ok)

    def _put(self, P, ok):
        q = self.q; self.q = self.qavg(); SO.ScanOdo.add_kf(self, P, ok); self.q = q


class Avg10(Avg): M = 10
class Dense(SO.ScanOdo): KF_D, OLD_N = 0.15, 16
class DenseAvg(Avg): KF_D, OLD_N = 0.15, 16
class DenseAvg10(Avg10): KF_D, OLD_N = 0.10, 24
class Far(SO.ScanOdo): KF_R = 3.0
class Far16(SO.ScanOdo): KF_R, OLD_N = 3.0, 16
class FarDense(SO.ScanOdo): KF_D, KF_R, OLD_N = 0.15, 3.0, 32
class Dense32(SO.ScanOdo): KF_D, OLD_N = 0.10, 32
V = {'對遠': Far, '對遠16張': Far16, '對遠＋放密32張': FarDense, '放密32張': Dense32, '現在': SO.ScanOdo, '平均5張': Avg, '平均10張': Avg10, '放密': Dense, '放密＋平均': DenseAvg, '更密＋平均10張': DenseAvg10}


def one(a):
    run, sd, nm = a; d = M + 'evaluation/runs/m8house_d2_unified_%d/' % run; A = np.load(d + 'log.npz')['L']; S = np.load(d + 'scans.npz')['S']; T = O.times(d); ev = {'柱看': T['attach_cyl'][0] - 14, '柱抓': T['attach_cyl'][0], '把看': T['drawer_pose'][0], '把抓': T['attach_drawer'][0]}
    S = S[S[:, 0] < ev['把抓'] + 1]; base = odo_err.OdoErr(.01, .01, .005, 60, sd, 'start'); rng = np.random.default_rng(7000 + sd); so = V[nm](-math.pi, 2 * math.pi / 359, skip=((0., 0., 1.05),)); E = []; tl = S[0, 0]; ix = np.clip(np.searchsorted(A[:, 0], S[:, 0]), 0, len(A) - 1); w = 0
    for s, i in zip(S, ix):
        q = A[i, 1:4]; qw = base.step(q, max(s[0] - tl, 1e-3)); tl = s[0]; r = np.where(np.isfinite(s[4:]), s[4:], np.inf); r = r + rng.normal(0, .015, len(r)); w0 = time.process_time(); e = so.step(qw, r) - q; w += time.process_time() - w0; E.append([s[0], e[0], e[1]])
    E = np.array(E); at = lambda t: np.mean(E[(E[:, 0] >= t - .15) & (E[:, 0] <= t + .15)], 0)[1:]                      # 0.3 秒平均：接近線上 0.2 秒平順
    return run, nm, *(1e3 * (at(ev['柱抓']) - at(ev['柱看']))), *(1e3 * (at(ev['把抓']) - at(ev['把看']))), 1e3 * w / len(S), len(so.kf)


if __name__ == '__main__':
    N, NS = int(sys.argv[1]), int(sys.argv[2]); F = [r['run'] for r in map(json.loads, open(M + '後續研究/E_整機協調比較/新情況40種_1228/isaac.jsonl')) if r['group'] == 'NM' and r['verdict'].startswith('OK')]; F = [f for f in F if 'drawer_pose' in O.times(M + 'evaluation/runs/m8house_d2_unified_%d/' % f)][:N]; t0 = time.time()
    with Pool(2) as p: R = p.map(one, [(r, int(os.environ.get("SEED0", 9000)) + 10 * r + k, n) for n in sys.argv[3:] for r in F for k in range(NS)], chunksize=1)
    print('| 做法 | 圓柱 標準差／最大／超過 5 mm | 抽屜把手 標準差／最大／超過 5 mm | 每張 ms | 影格數 |\n|---|---|---|---|---|')
    for n in sys.argv[3:]:
        X = np.array([r[2:] for r in R if r[1] == n]); f = lambda A: '%.1f／%.1f／%d' % (np.sqrt((A ** 2).sum(1).mean() / 2), np.hypot(*A.T).max(), (np.hypot(*A.T) > 5).sum()); print('| %s | %s | %s | %.2f | %.0f |' % (n, f(X[:, :2]), f(X[:, 2:4]), X[:, 4].mean(), np.median(X[:, 5])))
    print('n＝%d，%.0f 秒' % (len(F) * NS, time.time() - t0))
