#!/usr/bin/env bash
# 分工天花板測試第二版（div_ceiling.py）：載入新版的完整設定（預設 C20）後執行；一種格局一個程序。
# 用法：div.sh scene <編號> ／ div.sh batch <輸出.jsonl> <起> <迄> <工作數> ／ div.sh report <輸出.jsonl>
M=/home/howardchen/masterthesis; H=$M/evaluation/b_weight; cd $M/evaluation
if [ "$1" = batch ]; then OUT=$(realpath -m "$OLDPWD/$2" 2>/dev/null || echo "$2"); [ "${2:0:1}" = / ] && OUT=$2; seq "$3" "$4" | xargs -P "$5" -I{} bash $H/div.sh run "$OUT" {} {}; exec bash $H/div.sh report "$OUT"; fi
set -a; . $M/mission/config/task.env; . $M/mission/config/candidate_b_weight2.env; set +a; : "${CFG:=C20}"
read -r -a X <<< "$(grep -m1 "^ *$CFG) ARGS=(" $H/mission_one.sh | sed -e 's/^[^(]*(//' -e 's/).*//' -e 's/PRESET=[^ ]* *//' -e 's/"//g')"
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PASS_POOL=0 "${X[@]}" nice -n 15 /usr/bin/python3 -W ignore "${DIV_PY:-$H/div_ceiling.py}" "$@" 2> >(grep -v '^#EARLY\|b_weight' >&2)
