# 推抽屜（夾著筆關抽屜）與夾圓柱修正 — 2026-12-26 晚

Howard：「最值得先改的是車停著等手的約 27 秒 這個確實不符合移動中操作的理念了」。

| 資料夾 | 內容 |
|---|---|
| `離線計算/` | 推抽屜可不可行、淨空、關節速度、看筆角度、關門角速度、不先直抬 的離線核對 |
| `測試跑法/` | 兩條快速模擬車道的清單與啟動檔、裝檔與插清單的小程式 |
| `分析/` | 夾圓柱誤差、車停著的時間（`still_q.py`）、手臂急動分段（`jerkseg.py`）、整趟時刻（`trip_cmp.py`）、Isaac 推抽屜核對（`isa.py`） |

程式本身在 `evaluation/`（`drawer_push.py`、`door_drawer_ctrl.py`、`door_close_ctrl.py`、`door_pick_ctrl.py`、`motm_b/b_d2_node.py`），全部是預設關的開關；組合寫在 `evaluation/b_weight/mission_one.sh` 的 C22／C23／C24。這些小程式裡的路徑指向當時的暫存資料夾，重開機後要改路徑才能跑。

結果與結論寫在上一層的 [README.md](../README.md)「車停著等手」一節。
