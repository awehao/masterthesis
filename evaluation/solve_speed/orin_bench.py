"""實機電腦（12/15 Howard：Jetson AGX Orin 64GB）求解測速；不需 ROS、不需 Isaac。

量三件事：
  1. 全身求解重播：擷取的 73 筆住宅任務求解（evaluation/solve_speed/bench_data/cap），原路徑 vs WB_FAST，各取 reps 次最小值。
     同時核對解與擷取當時相同（du／da 很小、狀態與退回原因一致）＝這台機器上程式行為沒變。
  2. 淨空單點耗時：停止掃掠每拍約 22 個取樣點、每點一次 clear_door_fast（茶几段真實姿態 200 個）。
  3. 環境：CPU、核數、Python／numpy／scipy／osqp 版本、numpy 連的 BLAS。
GI 暖啟動（GI_WARM）要逐拍連續的求解才看得出效果，這裡不量（擷取是抽樣的）。

用法（在專案根目錄）：
  python3 evaluation/solve_speed/orin_bench.py [--reps 3] [--out evaluation/solve_speed/bench_<主機名>.json]
需要：numpy（1.26 測過）、scipy、osqp 1.x。Orin 上建議先 sudo nvpmodel -m 0 && sudo jetson_clocks（最高效能模式、時脈固定），量到的才是上限。
"""
import argparse
import json
import os
import platform
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
EV = os.path.dirname(HERE)
ROOT = os.path.dirname(EV)
DATA = os.path.join(HERE, 'bench_data')


def env_info():
    import numpy as np
    out = dict(host=socket.gethostname(), machine=platform.machine(), python=sys.version.split()[0], cpu_count=os.cpu_count(), numpy=np.__version__)
    try:
        out['cpu_model'] = [l_.split(':', 1)[1].strip() for l_ in open('/proc/cpuinfo') if l_.lower().startswith(('model name', 'cpu part'))][:2]
    except Exception:                                                 # noqa: BLE001
        pass
    for m in ('scipy', 'osqp'):
        try:
            out[m] = __import__(m).__version__
        except Exception as e:                                        # noqa: BLE001
            out[m] = 'missing:' + repr(e)[:60]
    try:
        cfg = np.show_config(mode='dicts')
        out['blas'] = cfg.get('Build Dependencies', {}).get('blas', {}).get('name')
    except Exception:                                                 # noqa: BLE001
        out['blas'] = None
    for p in ('/etc/nv_tegra_release',):
        if os.path.exists(p):
            out['l4t'] = open(p).readline().strip()[:120]
    try:
        out['nvpmodel'] = subprocess.run(['nvpmodel', '-q'], capture_output=True, text=True, timeout=5).stdout.strip()[:200]
    except Exception:                                                 # noqa: BLE001
        pass
    w = time.perf_counter()                                           # 單核基準：220×120×220 矩陣乘（netlib 參考 BLAS 約 1.8 ms、OpenBLAS 約 0.1 ms）
    a, b = np.random.default_rng(0).random((220, 120)), np.random.default_rng(1).random((120, 220))
    for _ in range(20):
        a @ b
    out['matmul_220x120x220_ms'] = round((time.perf_counter() - w) * 1e3 / 20, 3)
    return out


def replay(env, reps):
    """子程序跑 replay.py（開關在匯入前生效）。"""
    tmp = os.path.join(DATA, '_replay_%d.json' % os.getpid())
    cmd = [sys.executable, os.path.join(HERE, 'replay.py'), os.path.join(DATA, 'cap'), '--reps', str(reps), '--out', tmp, '--env'] + env
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT)
    if r.returncode != 0 or not os.path.exists(tmp):
        return dict(error=(r.stderr or r.stdout)[-1500:])
    d = json.load(open(tmp))
    os.remove(tmp)
    import numpy as np
    by = {}
    for x in d['rows']:
        by.setdefault(str(x.get('cls')), []).append(x['ms'])
    d['summary']['by_cls'] = {k: dict(n=len(v), p50=round(float(np.median(v)), 2), p95=round(float(np.percentile(v, 95)), 2), max=round(float(max(v)), 2)) for k, v in by.items()}
    return d['summary']


def clearance(n_rep):
    sys.path.insert(0, EV)
    sys.path.insert(0, os.path.join(ROOT, 'src', 'ammr_wholebody_mpc'))
    import numpy as np
    import door_clear_door_fast as CF
    z = np.load(os.path.join(DATA, 'x_samples.npz'))
    X, T = z['X'], z['T_WH_bind']
    CF.clear_door_fast(X[0], T)                                       # 第一次含靜態幾何建置，不計
    ms = []
    for _ in range(n_rep):
        for x in X:
            x2 = x.copy(); x2[3:9] += np.random.default_rng(len(ms)).normal(0, 1e-3, 6)   # 避開自碰撞重用快取（實跑每點都不同）
            w = time.perf_counter(); CF.clear_door_fast(x2, T); ms.append((time.perf_counter() - w) * 1e3)
    ms = np.array(ms)
    return dict(n=len(ms), p50=round(float(np.median(ms)), 3), p95=round(float(np.percentile(ms, 95)), 3), max=round(float(ms.max()), 3),
                sweep22_serial_ms_p50=round(22 * float(np.median(ms)), 2), note='停止掃掠每拍約 22 點；控制器分給計算池（桌機／筆電 6 程序）')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--reps', type=int, default=3)
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    out = dict(t=time.strftime('%Y-%m-%d %H:%M:%S'), env=env_info())
    print(json.dumps(out['env'], ensure_ascii=False), flush=True)
    for name, env in (('orig', ['WB_FAST=0']), ('wb_fast', ['WB_FAST=1'])):
        w = time.perf_counter()
        out['replay_' + name] = replay(env, a.reps)
        print(name, json.dumps(out['replay_' + name], ensure_ascii=False)[:600], '(%.0f s)' % (time.perf_counter() - w), flush=True)
    out['clearance'] = clearance(1)
    print('clearance', json.dumps(out['clearance'], ensure_ascii=False), flush=True)
    p = a.out or os.path.join(HERE, 'bench_%s.json' % socket.gethostname())
    json.dump(out, open(p, 'w'), ensure_ascii=False, indent=1)
    print('寫入', p)


if __name__ == '__main__':
    main()
