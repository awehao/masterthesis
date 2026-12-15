#!/usr/bin/env python3
"""第 30 頁動畫資料：從三個導航布局的 W-GMPC 正式比較記錄（rosbag）抽出機器人與行人位置。

記錄對應論文圖 4.2 各布局所畫的配置（*_crossing_k1），方法為 gmpc_scan（本研究方法）。
機器人位姿：map→odom（AMCL）∘ odom→base_footprint（evaluation/analyze.py 的 extract_robot_map_pose）；
行人：/model/dyn_obs_*/pose（模擬器真值）。時間由第一筆 /plan 起算（同 analyze.py 的到達時間定義），取到 CSV 記錄的到達時間後 1 s，10 Hz 取樣。
用法（需 ROS 2 Jazzy）：source /opt/ros/jazzy/setup.bash && python3 抽取重播資料.py
輸出：重播資料_三布局.json
"""
from pathlib import Path
import csv
import json
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "evaluation"))
import analyze as AZ                                                  # noqa: E402

out = {}
for layout in ("n1_bigarena", "n1_office", "n1_warehouse"):
    row = next(csv.DictReader(open(ROOT / f"evaluation/results/n1main/{layout}_crossing_k1_gmpc_scan.csv")))
    msgs = AZ.read_bag(row["bag"])
    t0 = msgs["/plan"][0][0] / 1e9                                     # 到達時間的起點＝第一筆 /plan（同 analyze.py）
    rt, rx = AZ.extract_robot_map_pose(msgs)
    t_end = float(row["arrival_time_s"]) + 1.0
    ts = np.arange(0.0, t_end + 1e-9, 0.1)
    robot = np.c_[np.interp(t0 + ts, rt, rx[:, 0]), np.interp(t0 + ts, rt, rx[:, 1])]
    peds = {}
    for topic, lst in msgs.items():
        if topic.startswith("/model/dyn_obs_") and topic.endswith("/pose") and lst:
            name = topic.split("/")[2]
            pt = np.array([t for t, _ in lst]) / 1e9
            px = np.array([[m.pose.position.x, m.pose.position.y] for _, m in lst])
            peds[name] = np.c_[np.interp(t0 + ts, pt, px[:, 0]), np.interp(t0 + ts, pt, px[:, 1])].round(3).tolist()
    out[layout] = {"bag": row["bag"].split("/evaluation/")[-1], "success": row["success"],
                   "arrival_time_s": float(row["arrival_time_s"]), "dt": 0.1,
                   "robot": robot.round(3).tolist(), "peds": peds}
    print(layout, "到達", row["arrival_time_s"], "s；機器人起點", robot[0].round(2), "終點", robot[-1].round(2), "行人", len(peds))
(HERE / "重播資料_三布局.json").write_text(json.dumps(out, ensure_ascii=False))
