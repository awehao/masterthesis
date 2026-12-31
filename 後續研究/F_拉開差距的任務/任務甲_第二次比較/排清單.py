"""擁擠的家第二次比較的清單：先 8 趟一般的家（只跑新版），再 40 種沒用過的情況 × 4 種做法（同一種情況連著跑，順序輪流）。用法：排清單.py > 清單.txt"""
import random
r = random.Random(20270102); RL = '/home/howardchen/masterthesis/evaluation/b_weight/rl_base_v3_nav.npz'
FIX = 'HEAD_LOOK=2.2 HEAD_LOOK_BACK=0.6 BIN_ARC=0,-0.42,0.15,0,0,0 PICK_SEL_VLOW=0.06 REF_STALL_LOG=1'
C = 'OPEN_KEEP_RETRY=2,5 OPEN_LEAF_BAND=0.15 PICK_PASS_SLOW=0.05,0.11 RET_LEAF_PAD=0.115 DR_PUSH_NOSTATIC=1 PICK_SEL_RETRY=8 ' + FIX
H = 'M8_SCENE_REG=20261230_m8_house_hard2_scene.json D2_WALKER_SPEED_SCALE=1.6 ' + C
M = [('NM', 'EXAM_AS=new'), ('NS', 'EXAM_AS=stop'), ('NH', 'EXAM_AS=holistic'), ('NH', 'EXAM_AS=rl RL_STOP_RULE=close RL_BASE=' + RL)]
T = [r.uniform(22.8, 34.9) for _ in range(40)]; Tn = [r.uniform(22.8, 34.9) for _ in range(8)]
for i in range(8): print(951 + i, 'NM', 'D2_WALKER_T0=%.2f' % Tn[i], *(['LAY=B'] if i % 2 else []), C, 'EXAM_AS=normal')
for i in range(40):
    for k in range(4): g, x = M[(i + k) % 4]; print(901 + i, g, 'D2_WALKER_T0=%.2f' % T[i], H, x)
