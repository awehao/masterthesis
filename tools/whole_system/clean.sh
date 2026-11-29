#!/usr/bin/env bash
# 整機資料夾清理（組裝後執行）：去掉實驗紀錄、報告工具、分析與影片工具；逐趟產物改成標定資料夾；設定檔註解改成中性說明。
set -eu
SRC=/home/howardchen/masterthesis
DST=${1:-/home/howardchen/ammr_wholebody_system}
SP=$(dirname "$0")
cd "$DST"
# 1. 報告與只寫不讀的舊輸出
rm -f evaluation/seed_batch_analyze.py
rm -rf evaluation/results/door evaluation/results/vision evaluation/results/wgmpc_drawer_open_close.yaml evaluation/results/mission/mission_obstacles_m8_house_r2.json
# 2. 控制器 import 時讀的逐趟產物 → evaluation/calibration/
mkdir -p evaluation/calibration/door_bind_ref evaluation/calibration/grasp_ref evaluation/calibration/place_plan_ref
mv evaluation/runs/m8house_door_full_2/{plan.npz,log.npz,result.json} evaluation/calibration/door_bind_ref/
mv evaluation/runs/phf_01_M/task.json evaluation/calibration/grasp_ref/
mv evaluation/runs/bottle_n2_smoke2/plan.json evaluation/calibration/place_plan_ref/
rm -rf evaluation/runs
sed -i "s#'runs', 'm8house_door_full_2'#'calibration', 'door_bind_ref'#" evaluation/door_ahead_case.py evaluation/motm_dry/stub_isaac_d2.py
sed -i "s#'runs', 'phf_01_M', 'task.json'#'calibration', 'grasp_ref', 'task.json'#" evaluation/door_offline_check_v1.py
sed -i "s#'runs', 'bottle_n2_smoke2', 'plan.json'#'calibration', 'place_plan_ref', 'plan.json'#" evaluation/test_bottle_place.py
cat > evaluation/calibration/README.md <<'EOF'
# 標定資料（控制器在 import 時讀取）

| 資料夾 | 內容 | 讀取者 |
|---|---|---|
| `door_bind_ref/` | 門把綁定幾何參考（綁定位姿、門角、插入偏移估計、綁定時的手臂構型） | `door_ahead_case.py`、`motm_dry/stub_isaac_d2.py` |
| `grasp_ref/` | 門把抓取基準（設計抓取旋轉、抓取深度） | `door_offline_check_v1.py` |
| `place_plan_ref/` | 放置規劃格式參考 | `test_bottle_place.py` |
EOF
# 3. 舊場景預設 → 格局 A（實跑一律由 task.env 指定場景；此處只換「未設環境變數」時的預設）
grep -rl "20261112_m8_house_scene.json\|20261111_m8_full_scene.json" evaluation --include=*.py | xargs -r sed -i "s#20261112_m8_house_scene.json#20261121_m8_house_r2w3_scene.json#g; s#20261111_m8_full_scene.json#20261121_m8_house_r2w3_scene.json#g"
rm -f evaluation/experiments/20261112_m8_house_scene.json evaluation/experiments/20261111_m8_full_scene.json
# 4. 導航比較：不放實驗情境；起終點清單改名放 evaluation/nav_routes/（情境用產生器依種子重建）
rm -rf evaluation/experiments/n1_scenarios
mkdir -p evaluation/nav_routes
for m in n1_bigarena n1_office n1_warehouse; do mv evaluation/results/n1_poses_$m.csv evaluation/nav_routes/$m.csv; done
# 5. 登錄＋凍結：改寫成簡潔版（只記趟號、說明、設定、時間；程式雜湊清單在 mission/config/freeze_files.txt）
rm -f evaluation/experiments/20261119_m8_house_d2_unified31_freeze.sha256
L=$(ls -t "$SRC"/evaluation/experiments/20261119_m8_house_d2_unified*_freeze.sha256 | head -1)
awk '{print $2}' "$L" | grep -v "_registration.json$" | while read -r f; do [ -f "$DST/$f" ] && echo "$f"; done | sort -u > mission/config/freeze_files.txt
cat > mission/tools/make_registration.py <<'EOF'
#!/usr/bin/env python3
"""Isaac 趟次登錄＋凍結：寫 evaluation/experiments/20261119_m8_house_d2_unified<N>_registration.json（趟號、說明、設定、時間），
並把 mission/config/freeze_files.txt 列的程式與場景檔雜湊成 ..._freeze.sha256；run_d2_isaac.sh 起跑前核對，不符拒跑。
用法：make_registration.py N TAG '本趟說明' ['設定追加'] ['控制追加；以；分隔']"""
import json
import os
import subprocess
import sys
import time

WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
N, tag, note = int(sys.argv[1]), sys.argv[2], sys.argv[3]
cfg_add = sys.argv[4] if len(sys.argv) > 4 else ''
ctrl_add = [x for x in (sys.argv[5].split('；') if len(sys.argv) > 5 else []) if x]
pre = os.path.join('evaluation', 'experiments', f'20261119_m8_house_d2_unified{N}')
reg = dict(run_id=f'm8house_d2_unified_{N}', tag=tag, note=note, config=cfg_add, control=ctrl_add, time=time.strftime('%F %T'),
           machine=subprocess.run(['hostname'], capture_output=True, text=True).stdout.strip())
os.chdir(WS)
json.dump(reg, open(pre + '_registration.json', 'w'), ensure_ascii=False, indent=1)
files = [l.strip() for l in open(os.path.join('mission', 'config', 'freeze_files.txt')) if l.strip() and os.path.exists(l.strip())]
files = sorted(set(files + [pre + '_registration.json']))
out = subprocess.run(['sha256sum'] + files, capture_output=True, text=True, check=True).stdout
open(pre + '_freeze.sha256', 'w').write(out)
print(len(files), 'files frozen')
EOF
# 6. 分析、影片、資料收集工具（不屬於整機控制）
rm -f mission/launch/compare_walkers.sh mission/launch/make_videos.sh mission/launch/make_follow4x.sh mission/launch/seg_collect.sh mission/launch/seg_train.sh
rm -f mission/tools/compare_walkers.py mission/tools/replay_walkers.py mission/tools/motion_quality.py mission/tools/tick_budget.py mission/tools/handle_close_check.py
rm -f mission/code/nav/NAV_VERSION.md mission/code/README.md
find mission/code -xtype l -delete
rm -rf log
echo cleaned
