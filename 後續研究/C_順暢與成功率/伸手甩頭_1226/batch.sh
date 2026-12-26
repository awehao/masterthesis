#!/usr/bin/env bash
# batch.sh <parallel> <runs like "A575 B566"> <variant:KEY=VAL,KEY=VAL …>…   : offline reach for every variant × run, then one summary line per variant
S=/tmp/claude-1000/s/234175212920/scratchpad/lead; P=$1; RS=$2; shift 2; L=()
for v in "$@"; do n=${v%%:*}; o=${v#*:}; for r in $RS; do [ -f "$S/$n/cyl_${CFG:-C24}_${r:1}_base.npy" ] || L+=("$S/$n ${r:0:1} ${r:1} ${o//,/ }"); done; done
printf '%s\n' "${L[@]}" | grep . | xargs -P $P -I{} bash -c "bash $S/one.sh {}"
for v in "$@"; do env -u VIRTUAL_ENV PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 /usr/bin/python3 $S/sw.py $S/${v%%:*} | { [ -n "$FULL" ] && cat || tail -1; }; done
