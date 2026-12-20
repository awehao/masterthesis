#!/usr/bin/env bash
# 12/20 Howard「比較現在最好的權重跟還未加入學習的住宅整合任務」：原主線 O（不帶倍率、原速）用現在程式重跑種子 1–3，
# 失敗同種子重跑（每種子最多 3 趟，只比成功趟）。結果寫 mission_check2_1/runs.jsonl（標籤 bm4_O_s<種子>[b|c]）。
M=/home/howardchen/masterthesis; OUT=$M/後續研究/B_學習式權重/mission_check2_1
for s in 1 2 3; do
  for a in "" b c; do
    TAG=bm4_O_s${s}${a}
    bash $M/evaluation/b_weight/mission_one.sh $OUT $TAG $s O
    ok=$(grep -a "\"tag\": \"${TAG}r\?\"" $OUT/runs.jsonl | tail -n 1 | grep -c '"ok": true')
    [ "$ok" = 1 ] && break
  done
done
for p in $(pgrep -f "[s]tub_end_guard.sh bm4_O"); do kill $p; done
echo "mission_orig done $(date '+%m-%d %H:%M:%S')"
