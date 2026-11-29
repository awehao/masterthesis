#!/usr/bin/env bash
# 組裝 ~/ammr_wholebody_system：目前定案的整機控制（住宅任務 W-GMPC＋封存導航）。保留與原專案相同的相對目錄（evaluation/、mission/、src/），啟動腳本不用改路徑。
set -eu
SRC=/home/howardchen/masterthesis
DST=${1:-/home/howardchen/ammr_wholebody_system}
SP=$(dirname "$0")
RS="rsync -a --exclude=__pycache__ --exclude=*.pyc"
mkdir -p "$DST"
cd "$SRC"
# ── ROS 2 套件 ──
mkdir -p "$DST/src"
$RS --exclude=maps/ --exclude=worlds/ src/ammr_bringup "$DST/src/"
mkdir -p "$DST/src/ammr_bringup/maps" "$DST/src/ammr_bringup/worlds"
for m in mission_house_m8b mission_house_e0b n1_bigarena n1_office n1_warehouse; do
  cp src/ammr_bringup/maps/$m.yaml src/ammr_bringup/maps/$m.pgm "$DST/src/ammr_bringup/maps/"
  cp src/ammr_bringup/worlds/$m.sdf "$DST/src/ammr_bringup/worlds/"
done
$RS src/my_omnibot_description "$DST/src/"
$RS --exclude=install/ --exclude=build/ --exclude=log/ src/ammr_wholebody_mpc "$DST/src/"
$RS src/ammr_navigation "$DST/src/"
$RS src/xarm_ros2/xarm_description "$DST/src/"
# ── 控制器、監督、執行器（import 閉包 121 模組）＋啟動鏈 ──
python3 -c "import json;print('\n'.join(json.load(open('$SP/py_closure.json'))))" > "$SP/py_list.txt"
grep -v '^evaluation/holistic_qp.py$' "$SP/py_list.txt" | $RS --files-from=- ./ "$DST/"
for f in evaluation/run_guarded_v3.sh evaluation/run_d2_isaac.sh evaluation/motm_dry/run_d2_stub.sh \
         evaluation/run_omnibot_dynamic.sh evaluation/record.sh evaluation/analyze.py evaluation/archive_experiment_manifest.sh evaluation/case_start_check.py \
         evaluation/goal_watcher.py evaluation/gz_truth_relay.py evaluation/preposition_obstacles_gz.py evaluation/publish_case_start.py evaluation/trial_start.py \
         evaluation/m8_house_scene_build_r2.py evaluation/m8_house_scene_build_e0b.py; do
  [ -f "$f" ] && $RS -R "$f" "$DST/"
done
cp 第八次進度報告素材/產生程式/seed_batch_analyze.py "$DST/evaluation/"
# ── 場景、模型、辨識參數、視覺權重 ──
mkdir -p "$DST/evaluation/experiments" "$DST/evaluation/results/mission" "$DST/evaluation/models" "$DST/evaluation/house_seg_ckpt/run3"
for f in 20261121_m8_house_r2w3_scene.json 20261128_m8_house_r2w3c_scene.json 20261129_m8_house_e0b_scene.json 20261112_m8_house_scene.json 20261111_m8_full_scene.json \
         20261119_m8_house_d2_unified31_freeze.sha256; do
  cp evaluation/experiments/$f "$DST/evaluation/experiments/"
done
for f in mission_obstacles_m8_house_r2w3.json mission_obstacles_m8_house_r2w3c.json mission_obstacles_m8_house_e0b.json mission_obstacles_m8_house_r2.json; do
  [ -f evaluation/results/mission/$f ] && cp evaluation/results/mission/$f "$DST/evaluation/results/mission/"
done
cp evaluation/results/wgmpc_arm_sp_ident_free4.json "$DST/evaluation/results/"
for f in results/vision/V0_spec.yaml results/vision/D1_shadow_spec.yaml results/wgmpc_drawer_open_close.yaml results/door/door_offline_v1.json results/door/door_offline_v0.json; do
  [ -f evaluation/$f ] && $RS -R "evaluation/$f" "$DST/"
done
cp evaluation/models/omni_bot_manip.urdf evaluation/models/omni_bot_wholebody_expanded.urdf "$DST/evaluation/models/"
sed -i "s#file://$SRC/#file://$DST/#g" "$DST/evaluation/models/"*.urdf
cp evaluation/house_seg_ckpt/run3/best.pth evaluation/house_seg_ckpt/run3/meta.json evaluation/house_seg_ckpt/run3/best_dev.json "$DST/evaluation/house_seg_ckpt/run3/"
# ── mission：啟動、設定、工具 ──
mkdir -p "$DST/mission/logs"
$RS mission/launch mission/config mission/tools "$DST/mission/"
sed -i "s#$SRC/#$DST/#g" "$DST/mission/tools/stub_end_guard.sh" "$DST/mission/tools/replay_walkers.py"
# 凍結清單：新資料夾不含歷史場景檔 ⇒ 只雜湊存在的檔案
python3 - "$DST/mission/tools/make_registration.py" <<'EOF'
import sys
p = sys.argv[1]; s = open(p).read()
old = "files = sorted(set(files))"
assert s.count(old) == 1
s = s.replace(old, "files = sorted(set(f for f in files if os.path.exists(os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), f))))   # 整機資料夾：只雜湊存在的檔案")
open(p, 'w').write(s)
EOF
# mission/code：功能分類符號連結（只留指向已收錄檔案的連結）
$RS mission/code "$DST/mission/"
find "$DST/mission/code" -xtype l -delete
echo "assembled $(du -sh "$DST" | cut -f1)"
# ── 標定資料（控制器 import 時讀取；只取被讀到的檔案）──
cd "$SRC"
for f in evaluation/runs/m8house_door_full_2/plan.npz evaluation/runs/m8house_door_full_2/log.npz evaluation/runs/m8house_door_full_2/result.json \
         evaluation/runs/phf_01_M/task.json evaluation/runs/bottle_n2_smoke2/plan.json; do
  $RS -R "$f" "$DST/"
done
$RS -R evaluation/far_dry/geom.json evaluation/far_dry/handle_est_far_live.json "$DST/"    # 感測器幾何（雷射高度等）、遠距門把估計初值
# ── 導航比較（三張地圖）：情境（N1 第二版）、起終點 ──
$RS -R evaluation/experiments/n1_scenarios evaluation/results/n1_poses_n1_bigarena.csv evaluation/results/n1_poses_n1_office.csv evaluation/results/n1_poses_n1_warehouse.csv "$DST/"
