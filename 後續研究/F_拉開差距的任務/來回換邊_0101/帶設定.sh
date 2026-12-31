#!/usr/bin/env bash
# 讀 task.env＋smooth.env 後執行
set -a; for f in mission/config/task.env mission/config/smooth.env; do while IFS= read -r l; do l="${l%%#*}"; l="$(sed 's/[[:space:]]*$//' <<<"$l")"; [[ "$l" =~ ^[A-Za-z_][A-Za-z0-9_]*= ]] && export "$l"; done < $f; done; set +a
export M8_SCENE_REG=20261230_m8_house_hard2_scene.json
exec env -u VIRTUAL_ENV PATH=/usr/bin:/bin OMP_NUM_THREADS=1 "$@"
