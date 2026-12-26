# 隨機格局：只測底盤選位實際會挑的那個站位（第一個候選），用現在裝的控制器
import sys, os
sys.path.insert(0,'/home/howardchen/masterthesis/evaluation/b_weight'); sys.path.insert(0,'/home/howardchen/masterthesis/evaluation')
sys.path.insert(0,'/tmp/claude-1000/s/234175212920/scratchpad/div/first/carrot')
import div_ceiling; assert 'carrot' in div_ceiling.__file__
import div_learn as L
c0=L.D.cands
L.D.cands=lambda *a,**k: c0(*a,**k)[:1]
L.DW.wide=lambda *a,**k: ([], {})
L.collect(sys.argv[2],int(sys.argv[3]))
