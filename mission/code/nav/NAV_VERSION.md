# 封存導航版本（2026-11-27 起：住宅任務版）

Howard 11/27 指定：封存導航改成**住宅任務實際在用的這一版**，N1 導航比較的「本研究方法」也是這版。
舊的封存說法（只有 `gmpc.py`／`gmpc_node.py`，9 月 `chain_final120.sh` 的鎖定參數）不再代表目前方法，留作歷史。

## 這一版是什麼

| 層 | 檔案（本資料夾的捷徑） | 說明 |
|---|---|---|
| 啟動整套 | `omni_bot_dynamic.launch.py` | 規劃器、GMPC、追蹤器、Shield、GUARD、參數 |
| 導航控制器 | `gmpc_task_node.py` | 任務擴充節點（`GMPC_TASK=1`），繼承 `gmpc_node.py` |
| 求解核心 | `gmpc_wb.py` | 共同核心（`GMPC_WB_CORE=1`，預設），底盤問題與封存 `gmpc.py` 逐位元相同 |
| 底層類別（不改） | `gmpc.py`、`gmpc_node.py` | 仍被上面兩個繼承／沿用 |
| 會車層 | `yield_side.py` | 8 s 等速預測選「減速 × 側移」、鎖邊（`D2_YIELD_SIDE=1 YS_PRED=1`） |
| 感知 | `scan_obstacle_tracker.py` | 雷射 → 動態障礙物（位置、速度、半徑） |
| 安全層 | `scan_safety_shield.py`、`wheel_limit_guard.py` | 原始雷射防護、輪級限制（四個比較方法共用） |
| 路徑 | `goal_to_plan_relay.py` | 目標 → 全域規劃（1 Hz 重規劃） |
| 基線（比較用） | `omni_bot_baseline.launch.py` | MPPI／DWB／RPP，同一套 Shield＋GUARD |

## 開關（照這樣開才是這一版）

住宅任務（`evaluation/run_d2_isaac.sh`）：

```
HEADING=1 GMPC_TASK=1 GUARD=1 SHIELD=1          # 導航
D2_YIELD_SIDE=1 YS_PRED=1                       # 會車層（mission/config/task.env）
```

純導航比較（N1，`evaluation/run_n1_batch.sh`／`run_n1_par.sh`）另加：

```
NAV_YIELD=1 M8_MAP=<布局>    # 會車層接在導航控制器的參考路線（住宅任務是接在全身控制器的參考路線，做法相同）
NAV_VMAX=0.26                # 四個方法平移速度上限一致（各軸＋GUARD 合成上限）
```

CBF／規劃的 6 個參數（`PLANNER_SCAN`、`CBF_ALPHA`、`CBF_SAFE_MARGIN`、`CBF_PRUNE_RANGE`、`CBF_FAR_STRIDE`、`PLAN_BLEND`）**不設**＝程式預設，與住宅任務相同。
`NAV_YIELD`、`NAV_VMAX`、GUARD 的 `v_xy_max` 都是不設就與原行為相同。

## 檔案雜湊（12/25 更新，git 2feaa51ad；之後改了任何一個，這一版就不再成立，要更新本檔）

11/27 晚更新：`gmpc_task_node.py` 加了 NAV_UNSTUCK（卡住解鎖）與 NAV_ZERO_OBS_VEL（N2 消融 B），`yield_side.py` 加了 YS_PRED_SPEED_ONLY（N2 消融 E）。
三者都是**預設關閉**，住宅任務（run_d2_isaac.sh、task.env）沒有設 ⇒ 住宅任務行為與上一版相同；雜湊因此改變。

11/27 深夜–11/28 又更新（當時漏改本檔的雜湊）：`yield_side.py` 加 YS_ESCAPE（緊急避讓）、`gmpc_task_node.py` 的 NAV_UNSTUCK 收斂條件與 NAV_ZERO_OBS_VEL 的前端出口。都是預設關閉。

12/25 更新：`gmpc_task_node.py` 加三個避障比較用的開關，**都不設＝與上一版相同**：
- `YS_METHOD=vo|mppi|dp|topo|old_kf`：會車層換成 `evaluation/yield_topo.py` 的替代做法（同一個接口：求解前只改參考視窗，GMPC 本身不動）。
- `YS_PATH=0`：不把實際規劃路徑交給替代做法。
- `NAV_CBF_KEEP=all|none|dyn|sta`：求解器的 CBF 看得到哪些障礙物；會車層照樣看得到全部。
  （`CBF_ENABLE=0` 不等於「只關 CBF」：障礙物清單會變成空的，會車層也跟著失效。N2 的 C 組就是這樣，紀錄裡會車層 0 次動作。）

同日 `omni_bot_dynamic.launch.py` 加 `SHIELD_D0`（Shield 靜止間距，不設＝0.05，與上一版相同）；另外 `run_omnibot_dynamic.sh`、`run_d2_isaac.sh`、`run_d2_stub.sh` 加 `LAUNCH_EXTRA`（把額外參數原樣交給 launch，不設＝空）。

12/25 下午與晚上，`gmpc_task_node.py` 又加了這些開關，**都不設＝與上一版相同**（不設時路徑與命令逐值相同）：

| 開關 | 做什麼 | 主要檔案 |
|---|---|---|
| `YS_PEDS=scan` | 會車層改用掃描輪廓估行人的位置和速度（避開四根柱子盲區造成的假移動） | `evaluation/scan_peds.py` |
| `PLAN_PEDS=1 PLANNER_SCAN=/scan_plan` | 送給全域規劃器的掃描，把行人換成他在車子到達時會在的位置 | `evaluation/plan_scan.py` |
| `PLAN_PEDS_TMAX=12.0 PLAN_PEDS_FRONT=3.0`（要先開 `PLAN_PEDS`） | 行人的位置最多往前推 12 秒（原本 5 秒），他前方再多擋 3 秒會走到的地方，路徑就不會畫在他前面、跟他同方向賽跑 | `evaluation/plan_scan.py` |
| `PATH_SMOOTH=0.40 PATH_SMOOTH_START=1` | 路徑先磨平再交給 GMPC（規劃器在 5 cm 格子上找路，路徑是折線） | `evaluation/path_smooth.py` |
| `PATH_SMOOTH_AHEAD=1 PATH_SMOOTH_AHEAD_D=0.50`（要先開 `PATH_SMOOTH`、`PLAN_PEDS`） | 磨平時，離行人「車子走到那裡時會在的位置」不到 0.5 m 的地方不准再靠近（原本只查眼前的障礙物） | `evaluation/path_smooth.py`、`gmpc_task_node.py` |
| `PATH_WIDE=1`（要先開 `PATH_SMOOTH`） | 磨平後，在左右 40 cm 內找最快的走法，自動往空處靠。**試過，不採用**：離牆限速改成看方向之後，它反而讓每條路線慢 1.4 秒 | `evaluation/path_smooth.py` |
| `PATH_RAW_DOOR=1.5`（12/26） | 車在臥室側、目標在門邊 1.5 m 內時，用原本的路徑（不把行人往前推、不磨平）。原因：往前推會讓路線往左繞 2 m、看不到把手；磨平會切過打開的門扇尾端 | `gmpc_task_node.py` |
| `NAV_VYMAX=0.001`（12/26，只在 Gazebo 對照用） | 不准側移的對照組；不設＝原本的側向速度上限 | `omni_bot_dynamic.launch.py` |
| `HALT_OBS=1` | 車已經停在目標上時，障礙物資料照樣送給全身控制器（原本會中斷） | 節點內 |
| `D2_CLEAR_COSTMAP=1`（寫在 `mission/config/task.env`，原本和新版都開） | 送出起點位置後清一次全域代價圖。導航開機先當自己在地圖原點，那段時間的掃描會標錯地方、之後清不掉，門口像被堵住（第 446、547、552 趟起步不動的原因） | 啟動腳本 |
| `NAV_PLANNER=theta`（**只供測試**） | 全域規劃器換成 Theta*。Gazebo 20 條沒有比較好，不採用 | 啟動檔 |
| `ODOM_ERR=wheel` 或 `wheel_imu`（**只供測試**） | 里程計不用真值，加上假設的輪子誤差（或輪子＋陀螺儀） | `evaluation/odom_err.py` |

避障比較的建議組合（**還沒升為預設，預設仍是原本那一版**）：

```
YS_METHOD=topo YT_BACK=0.2 YT_PAD=0.12 YS_PEDS=scan SHIELD_ALPHA=6.0 SHIELD_D0=0.0
PLAN_PEDS=1 PLANNER_SCAN=/scan_plan PLAN_PEDS_TMAX=12.0 PLAN_PEDS_FRONT=3.0 PATH_SMOOTH=0.40 PATH_SMOOTH_START=1 PATH_SMOOTH_AHEAD=1 PATH_SMOOTH_AHEAD_D=0.50 HALT_OBS=1
```

`PATH_WIDE=1` 不採用。依據：`後續研究/D_避障比較/README.md`。GMPC 核心（`gmpc.py`、`gmpc_wb.py`）、CBF、追蹤器門檻、Shield 程式都沒有改。

```
2a1e2148b0d4bc22  src/ammr_wholebody_mpc/ammr_wholebody_mpc/gmpc.py
887bbdd591b40ed1  src/ammr_wholebody_mpc/ammr_wholebody_mpc/gmpc_node.py
57a4e347aef7954a  src/ammr_wholebody_mpc/ammr_wholebody_mpc/gmpc_task_node.py
e6c8e82a668f28b9  src/ammr_wholebody_mpc/ammr_wholebody_mpc/gmpc_wb.py
e6db2380a74f041c  src/ammr_wholebody_mpc/ammr_wholebody_mpc/scan_obstacle_tracker.py
075746e562acf529  src/ammr_wholebody_mpc/ammr_wholebody_mpc/scan_safety_shield.py
11fc2ffc37290adb  src/ammr_wholebody_mpc/ammr_wholebody_mpc/wheel_limit_guard.py
7f52031211741748  src/ammr_wholebody_mpc/ammr_wholebody_mpc/goal_to_plan_relay.py
2508e250cff524e7  evaluation/yield_side.py
cca453a26e3bd2fb  evaluation/path_smooth.py
ea81a26fafce8bc0  evaluation/plan_scan.py
54d82bbfbe877ce8  evaluation/scan_peds.py
fb83a36b32480626  evaluation/yield_topo.py
260b7d4ddd8383ec  src/my_omnibot_description/launch/omni_bot_dynamic.launch.py
3900dae17c82cfed  src/ammr_wholebody_mpc/config/gmpc_params.yaml
898dce238b9e237a  src/my_omnibot_description/config/nav2_localization.yaml
```

核對：`cd ~/masterthesis && sha256sum <檔案> | cut -c1-16`
