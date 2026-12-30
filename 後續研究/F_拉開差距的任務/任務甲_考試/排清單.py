"""任務甲正式考試的清單：40 種沒用過的情況 × 5 種做法，同一種情況連著跑完再換下一種，順序輪流。用法：排清單.py <強化學習策略 .npz> > 清單.txt"""
import random, sys
r = random.Random(20261230); ALL = 'M8_SCENE_REG=20261230_m8_house_hard2_scene.json D2_WALKER_SPEED_SCALE=1.6 OPEN_KEEP_RETRY=2,5 OPEN_LEAF_BAND=0.15 PICK_PASS_SLOW=0.05,0.11 RET_LEAF_PAD=0.115 DR_PUSH_NOSTATIC=1 PICK_SEL_RETRY=8'
M = [('NM', 'EXAM_AS=new'), ('NS', 'EXAM_AS=stop'), ('NH', 'EXAM_AS=holistic'), ('NM', 'EXAM_AS=mpc WB_EULER=XYZ NAV_ZERO_OBS_VEL=1'), ('NH', 'EXAM_AS=rl RL_STOP_RULE=close RL_BASE=' + sys.argv[1])]
for i in range(40):
    t = r.uniform(22.8, 34.9)
    for k in range(5): g, x = M[(i + k) % 5]; print(601 + i, g, 'D2_WALKER_T0=%.2f' % t, ALL, x)
