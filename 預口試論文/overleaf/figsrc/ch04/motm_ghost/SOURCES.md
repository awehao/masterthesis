# 住宅代表案例之移動中操作疊影圖（residential_motm_ghost）

- 資料：`evaluation/runs/m8house_d2_unified_321`（第四章住宅代表案例：格局一、有行人，任務時間 343.8 s；與 `第四章_最新實驗重整版/data/experiment_snapshot.json` 之 `representative.run` 相同）之 `log.npz`（底盤位姿、六軸關節角、手指開度、門角）與 `result.json`（圓柱、抽屜開度、收納盒物件之紀錄）；場景登錄 `20261121_m8_house_r2w3_scene.json`。
- 更正（2026-12-03）：12/02 初版誤用 `m8house_d2_unified_173`（同格局另一趟，非論文代表案例），已全部改以 321 重算。
- 算圖：`render_ghost.py`（Isaac Sim 6.0.1，只依紀錄擺位＋算圖，不跑物理任務與控制）；鏡頭與時刻見 `spec.json`。每時刻算正常光照與只留環境光兩張，背景時將動態物件移至 100 m 外。行人（4 位）未繪出。
- 合成：`composite.py --thr 16`（環境光影像與背景相減取輪廓；非關鍵時刻透明度 0.45，關鍵時刻不透明且含陰影）。`door_drawer/` 為開門與抽屜兩段，`table/` 為茶几段（鏡頭另調後單獨重算）。
- 排版：`build_figure.py`（圖寬 4.8 in＝論文 0.8 倍文字寬），編號位置由相機參數投影紀錄之底盤位置。
    python3 -I build_figure.py ../residential_motm_ghost door=door_drawer:door_drawer table=table:table drawer=door_drawer:door_drawer
- 時刻（模擬時間，s；括號為 world.log 事件）：
  - 開門：42.3 接近（手臂收合）／47.3 邊走邊展臂（app_start 44.61 後）／50.6 抓持門把（bind 50.61，底盤停住）／53.3 門角約 55°／60.1 門角約 85°（release 60.06，關鍵）。
  - 茶几：118.6 接近（pick_start 116.41 後）／122.6 展臂接近／128.0 夾取（cyl_attach 128.01，關鍵；夾取區間底盤速度不低於 0.047 m/s）／132.0 持物離開（lifted 129.56 後、放入收納盒 134.61 前）。
  - 抽屜：167.2 接近（pick_dr_start 166.11 後）／170.0 展臂接近／180.0 抓持把手（drawer_attach 179.96，底盤近乎停止）／182.8 拉開 0.20 m（pulled 182.81，關鍵）。
