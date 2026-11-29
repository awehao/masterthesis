# 整機資料夾 ~/ammr_wholebody_system 的產生方式（2026-11-29）

1. `bash tools/whole_system/assemble.sh`：依 `py_closure.json`（`closure.py` 從監督、控制工作程序、Isaac 執行器、替身、門扇遮罩、紀錄節點追出的 import 閉包）複製程式；ROS 套件、五張地圖、場景、模型、權重、標定資料。
2. `bash tools/whole_system/clean.sh`：去掉報告／分析／影片工具與舊輸出；逐趟產物改到 `evaluation/calibration/`；舊場景預設改格局 A；登錄腳本改簡潔版（`mission/config/freeze_files.txt`）。
3. 之後手動做的（未寫進腳本）：`mission/config/*.env` 註解改中性（數值逐一比對相同）；ROS 套件刪舊 arena 情境、舊啟動檔、RViz；`make_n1_scenario.py` 起終點改寫 `evaluation/nav_routes/`；
   補回 Mask R-CNN 收資料／訓練、M0 辨識、Nav2 基線（MPPI／DWB／RPP）與 `run_n1_batch.sh`（路徑改新資料夾）；`.venv-dl0` 符號連結；README.md、command.md、`foxglove/ammr_layout.json`、`mission/code/README.md`。
4. 驗證：全部模組在新資料夾可 import（需命令列參數的腳本除外）；導航與基線啟動檔可解析；情境產生器可產生；colcon 乾淨重建通過。
