#!/usr/bin/env python3
"""一趟 Isaac 的結果一行（seed_batch_analyze 的判定＋組別＋速度與等待統計），加到指定的 jsonl。用法：isaac_row.py <趟號> <組> <種子> <jsonl> [備註 KEY=VAL ...]
沒有交權（啟動階段就失敗）⇒ 寫到同資料夾的 啟動失敗.jsonl、離開碼 3（呼叫端重跑；不算方法的失敗）。"""
import json, os, sys
WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
os.chdir(WS); sys.path.insert(0, '第八次進度報告素材/產生程式')
import seed_batch_analyze as SA                                       # noqa: E402
N, K, s, f = int(sys.argv[1]), sys.argv[2], int(sys.argv[3]), sys.argv[4]
try:
    a = SA.analyze(N)
except Exception as e:                                                # noqa: BLE001
    a = dict(run=N, verdict='分析失敗 %r' % e)
a.pop('seed', None)
D = 'evaluation/runs/m8house_d2_unified_%d/' % N
try:
    r = json.load(open(D + 'result.json')); w = json.load(open(D + 'd2_d2w.json')); ca = w.get('chain_align') or {}
    sy = r.get('sync') or {}
    a['speed'] = dict(sim_s=r.get('sim_s'), wall_s=r.get('wall_s'), rtf=round(r['sim_s'] / r['wall_s'], 2) if r.get('wall_s') else None, seg=sy.get('seg'), chain=sy.get('chain'), rel=sy.get('rel'), slow_steps=sy.get('slow_steps'))
    a['chain'] = {k_: ca.get(k_) for k_ in ('n_proposed', 'n_missing', 'n_differs')}
    a['base_dev'] = (w.get('rel_exec') or {}).get('dev_max_vs_proposal')
except Exception as e:                                                # noqa: BLE001
    a['speed'] = repr(e)[:120]
for kv in sys.argv[5:]:
    k_, v_ = kv.split('=', 1); a[k_] = v_
start_fail = not str(a.get('verdict')).startswith('OK') and not (a.get('marks') or {}).get('takeover')
out = os.path.join(os.path.dirname(f), '啟動失敗.jsonl') if start_fail else f
open(out, 'a').write(json.dumps(dict(group=K, seed=s, **a), ensure_ascii=False) + '\n')
sp = a['speed'] if isinstance(a.get('speed'), dict) else {}
print('第 %d 趟 %s 種子 %d：%s，任務 %s s，離行人最近（中心）%s m，實得 %s 倍速，底盤命令晚到 %s／%s%s' % (N, K, s, a.get('verdict'), a.get('mission_s'), a.get('walk_dmin'), sp.get('rtf'), (a.get('chain') or {}).get('n_missing'), (a.get('chain') or {}).get('n_proposed'), '（啟動失敗，不計）' if start_fail else ''))
sys.exit(3 if start_fail else 0)
