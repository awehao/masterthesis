#!/usr/bin/env bash
# 各家具的圓柱可達性地圖（離線，cyl_reach_map.py；CYL_FURN 選家具）
cd /home/howardchen/masterthesis
P=後續研究/B_學習式權重/placement
for f in coffee_table end_table_a end_table_b tv_stand media_cabinet side_table_bed desk dresser cabinet_a; do
  [ -f $P/reach_$f.json ] && continue
  CYL_FURN=$f M8_SCENE_REG=20261121_m8_house_r2w3_scene.json nice -n 19 taskset -c 15 env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 evaluation/cyl_reach_map.py $P/reach_$f > $P/reach_$f.log 2>&1
  echo "$f $(grep -c '^[0-9.-]* [0-9.-]* OK' $P/reach_$f.log)/$(grep -c '^[0-9.-]* [0-9.-]* \(OK\|--\)' $P/reach_$f.log)"
done
echo reach_all done
