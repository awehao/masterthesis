# 整機資料夾 ~/ammr_wholebody_system 的產生方式（2026-11-29）

1. `bash tools/whole_system/assemble.sh`：依 `py_closure.json`（`closure.py` 從監督、控制工作程序、Isaac 執行器、替身、門扇遮罩、紀錄節點追出的 import 閉包）複製程式；ROS 套件、五張地圖、場景、模型、權重、標定資料。
2. `bash tools/whole_system/clean.sh`：去掉報告／分析／影片工具與舊輸出；逐趟產物改到 `evaluation/calibration/`；舊場景預設改格局 A；登錄腳本改簡潔版（`mission/config/freeze_files.txt`）。
3. 之後手動做的（未寫進腳本）：`mission/config/*.env` 註解改中性（數值逐一比對相同）；ROS 套件刪舊 arena 情境、舊啟動檔、RViz；`make_n1_scenario.py` 起終點改寫 `evaluation/nav_routes/`；
   補回 Mask R-CNN 收資料／訓練、M0 辨識、Nav2 基線（MPPI／DWB／RPP）與 `run_n1_batch.sh`（路徑改新資料夾）；`.venv-dl0` 符號連結；README.md、command.md、`foxglove/ammr_layout.json`、`mission/code/README.md`。
4. 驗證：全部模組在新資料夾可 import（需命令列參數的腳本除外）；導航與基線啟動檔可解析；情境產生器可產生；colcon 乾淨重建通過。

## 2026-12-01 同步

- 控制模組：閉包內 19 個與原專案不同的檔，逐一核對「11/29 原版＋clean.sh 清理＝整機現存」（皆成立，無手改）後，改用現行原版＋同樣清理覆蓋。
- Holistic 定案（E0 使用的設定）⇒ `holistic_qp.py` 收入閉包（共 122 模組），`assemble.sh` 不再排除；`mission/config/freeze_files.txt` 加入。
- 格局 B v2（11/29 20:33 開口移位）：地圖 pgm、世界 sdf、場景登錄、行人與未知物、場景產生器。
- `command.md` 第 3 節加嚴格停車、Holistic、`WB_N` 三列；`README.md` 刪「Holistic 未收錄」。
- `mission/config/*.env` 數值與原專案逐鍵相同（只差註解）。
- 驗證：同步的 16 個模組在整機資料夾可 import（`stub_isaac_d2.py` 需命令列參數，原專案亦同）；未跑替身。
