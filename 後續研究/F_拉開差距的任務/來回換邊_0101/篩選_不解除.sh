# 不提早解除（YT_REL_PASS）篩選：第 1、2 步一起跑（關著、3 秒、5 秒 × 400 段）。跑之前寫好的標準在 README「接著查到的」。
cd /home/howardchen/masterthesis; A="np-hr30-wz50-sha60-shz0-sp-ppT120F30-psm40-pst-psa50"
FAM=hard NAMES=start,home bash 後續研究/F_拉開差距的任務/來回換邊_0101/bench.sh 不解除_篩選 1001-1200 "topo@BACK=0.2,PAD=0.12:$A;topo@BACK=0.2,PAD=0.12,REL_PASS=3:$A;topo@BACK=0.2,PAD=0.12,REL_PASS=5:$A" 8
