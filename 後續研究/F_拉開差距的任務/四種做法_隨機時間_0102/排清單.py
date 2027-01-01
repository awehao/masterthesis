"""40 種沒用過的情況（1401–1440）× 4 種做法，行人時間 0～1000 秒均勻隨機；同一種情況連著跑，順序輪流。修正都在 PRESET=smooth 裡，清單不再寫。用法：排清單.py > 清單.txt"""
import random
r = random.Random(20270102001); RL = '/home/howardchen/masterthesis/evaluation/b_weight/rl_base_v3_nav.npz'
H = 'M8_SCENE_REG=20261230_m8_house_hard2_scene.json D2_WALKER_SPEED_SCALE=1.6 REF_STALL_LOG=1'
M = [('NM', 'EXAM_AS=new'), ('NS', 'EXAM_AS=stop'), ('NH', 'EXAM_AS=holistic'), ('NH', 'EXAM_AS=rl RL_STOP_RULE=close RL_BASE=' + RL)]
T = [r.uniform(0.0, 1000.0) for _ in range(40)]
for i in range(40):
    for k in range(4): g, x = M[(i + k) % 4]; print(1401 + i, g, 'D2_WALKER_T0=%.2f' % T[i], H, x)
