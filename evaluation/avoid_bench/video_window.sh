#!/usr/bin/env bash
# 影片那段（90b）才跑的離線測試；影片一結束就收掉（兩個都可接續）
S=/tmp/claude-1000/s/088362368120/scratchpad; cd /home/howardchen/masterthesis
until grep -q "開始 90b_video.sh" $S/qrun.log; do sleep 5; done
echo "$(date +%T) 影片開始，離線測試開始"
run() { setsid "$@" & local p=$!
  while kill -0 $p 2>/dev/null; do
    if grep -q "結束 90b_video.sh" $S/qrun.log; then kill -TERM -- -$p; echo "$(date +%T) 影片結束，先收掉（可接續）"; return 1; fi; sleep 3; done
  wait $p; }
run bash evaluation/b_weight/passby.sh run 後續研究/C_順暢與成功率/有人走過_1226.jsonl 6 40 || exit 0
echo "$(date +%T) 有人走過 完成"
run env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 nice -n 10 /usr/bin/python3 evaluation/avoid_bench/lockstep.py --jobs 6 --fam n1 --seeds 313-352 --methods "topo@BACK=0.2,PAD=0.12-psm40-pst-psa50-sha60-shz0-sp-ppT120F30-gb" --out 後續研究/D_避障比較/data/對照台/v17gb_n1.jsonl || exit 0
echo "$(date +%T) 卡住就換路 難路線 完成"
run env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 nice -n 10 /usr/bin/python3 evaluation/avoid_bench/lockstep.py --jobs 6 --fam house --seeds 321-360 --methods "topo@BACK=0.2,PAD=0.12:np-psm40-pst-psa50-nd-sha60-shz0-sp-ppT120F30-gb" --out 後續研究/D_避障比較/data/對照台/v17gb_house.jsonl || exit 0
echo "$(date +%T) 卡住就換路 住宅 完成"
