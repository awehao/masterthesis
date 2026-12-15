#!/usr/bin/env bash
# 12/15：等段落策略搜尋（search_fixed.py … search_policy_1）結束 ⇒ 情境天花板檢查 scenario_panel_1（取代原 chain_rl.sh 自動開訓；RL 視結果再決定）
M=/home/howardchen/masterthesis; O=$M/後續研究/B_學習式權重/scenario_panel_1
while ps -eo args | grep -q "[s]earch_fixed.py .*search_policy_1"; do sleep 60; done
echo "policy search ended $(date '+%m-%d %H:%M:%S')"
sleep 60
while pgrep -f "[r]un_d2_stub.sh" > /dev/null; do sleep 20; done
cd $M && env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 -u evaluation/b_weight/scenario_panel.py $O
echo "panel exited $(date '+%m-%d %H:%M:%S')"
