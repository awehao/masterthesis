#!/usr/bin/env bash
# 12/15：等 chain_panel.sh（茶几段情境檢查）結束 ⇒ 開門段情境檢查 scenario_panel_door_1（Howard「不同任務權重也不同吧」）
M=/home/howardchen/masterthesis; O=$M/後續研究/B_學習式權重/scenario_panel_door_1
WAIT_PID=${1:?要給 chain_panel.sh 的 PID}
while kill -0 $WAIT_PID 2>/dev/null; do sleep 60; done
echo "table panel chain ended $(date '+%m-%d %H:%M:%S')"
sleep 60
while pgrep -f "[r]un_d2_stub.sh" > /dev/null; do sleep 20; done
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O --task door
echo "door panel exited $(date '+%m-%d %H:%M:%S')"
