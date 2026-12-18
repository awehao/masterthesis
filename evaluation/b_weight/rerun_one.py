"""面板補跑一趟（失敗重跑或無效趟替換）：同情境同組換新趟號，結果加進該面板 runs.jsonl（note 記原因）。
用法：rerun_one.py 面板資料夾 --task 任務 情境 組 新趟號 [原因]
例：rerun_one.py 後續研究/B_學習式權重/scenario_panel_rl4s2w_1 --task rl4s2w p1 s2 4 "r1 決策紀錄資料夾不存在、控制器中斷（設定錯誤，非策略失敗）"
只在沒有其他替身／面板在跑時用（一次一個）。"""
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
out = sys.argv[1]
i = sys.argv.index('--task')
s, k, r = sys.argv[i + 2], sys.argv[i + 3], int(sys.argv[i + 4])
why = sys.argv[i + 5] if len(sys.argv) > i + 5 else ''
import scenario_panel as SPN  # noqa: E402  （--task 由 sys.argv 讀）

tag = SPN.tag_of(s, k, r)
env = SPN.env_of(s, k)
t_ = time.time()
res = SPN.run_one(tag, env)
rec = dict(tag=tag, s=s, k=k, r=r, env=env, res=res, wall_s=round(time.time() - t_, 1), note=why)
with open(os.path.join(out, 'runs.jsonl'), 'a') as f:
    f.write(json.dumps(rec, ensure_ascii=False, default=str) + '\n')
print(tag, 'ok=%s T=%s dmin=%s why=%s' % (res.get('ok'), res.get('T_seg'), res.get('walker_dmin'), res.get('why')), flush=True)
