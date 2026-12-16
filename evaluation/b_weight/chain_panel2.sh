#!/usr/bin/env bash
# 12/16：茶几段情境檢查補跑（更正後：拿掉東側、c→c2 世界座標、跑法防呆）⇒ 開門段情境檢查
M=/home/howardchen/masterthesis; B=$M/後續研究/B_學習式權重
while pgrep -f "[r]un_d2_stub.sh" > /dev/null; do sleep 20; done
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $B/scenario_panel_1 >> $B/scenario_panel_1/panel.log 2>&1
echo "table panel exited $(date '+%m-%d %H:%M:%S')" >> $B/scenario_panel_1/panel.log
sleep 30
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $B/scenario_panel_door_1 --task door >> $B/scenario_panel_door_1/panel.log 2>&1
echo "door panel exited $(date '+%m-%d %H:%M:%S')" >> $B/scenario_panel_door_1/panel.log
