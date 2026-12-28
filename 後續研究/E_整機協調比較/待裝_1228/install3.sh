set -e; cd /home/howardchen/masterthesis; S=/tmp/claude-1000/s/088362368120/scratchpad
pgrep -f "[i]saac_m8|[r]un_d2_stub" && { echo 有模擬在跑，不裝; exit 1; }
/usr/bin/python3 - <<'P'
import ast
p='evaluation/motm_b/b_d2_node.py'; s=open(p).read()
a="'env', 'self', 'qd', 'b2')})"; assert s.count(a)==1
s=s.replace(a,"'env', 'self', 'qd', 'b2', 'robust', 'kb') if k_ in pl_})"); ast.parse(s); open(p,'w').write(s)
for p in('mission/config/smooth.env','後續研究/E_整機協調比較/待裝_1227/smooth.env'):
    s=open(p).read().rstrip('\n')+'''
B_HANDLE_LOOK=1.3        # 離停位剩 1.3 公尺還沒看過門把，就先開到門把正前方看一眼（平常 1.6 公尺外就看到了，不會用到）。關＝0
DR_PUSH_LAGS=0.5,1.0     # 選「夾著筆推抽屜」的走法時，車子慢 0.5、1 秒也要過；原來的走法都不過，就改成車子早點走到位。關＝空白
DC_LEAF_VTOL=0.06        # 關門時，速度跟門扇一致的「障礙物」當成門扇，不去避它；站著或走動的行人照樣避。關＝0
'''
    open(p,'w').write(s)
P
cp $S/pl/drawer_push.py evaluation/drawer_push.py; cp $S/pl/door_close_ctrl.py evaluation/door_close_ctrl.py
/usr/bin/python3 -m py_compile evaluation/drawer_push.py evaluation/door_close_ctrl.py evaluation/motm_b/b_d2_node.py
cmp mission/config/smooth.env 後續研究/E_整機協調比較/待裝_1227/smooth.env && grep -c "^[A-Z]" mission/config/smooth.env; git diff --stat -- evaluation/drawer_push.py evaluation/door_close_ctrl.py evaluation/motm_b/b_d2_node.py mission/config/smooth.env
