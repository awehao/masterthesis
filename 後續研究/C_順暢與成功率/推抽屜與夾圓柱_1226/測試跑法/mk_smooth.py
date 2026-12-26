# build the new smooth.env (final version = C24) from the present one, then check it key by key against mission_one.sh C24 + its preset
import re,shlex,subprocess,sys
R='/home/howardchen/masterthesis/'; s=open(R+'mission/config/smooth.env',encoding='utf-8').read()
def rep(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a[:70]); s=s.replace(a,b)
rep('# 順暢版（12/26；後續研究 C、D 的定案組合，跟 evaluation/b_weight/mission_one.sh 的 C16 完全相同）。','# 新版（12/26 晚定案；後續研究 C、D 的定案組合，跟 evaluation/b_weight/mission_one.sh 的 C24 完全相同）。')
rep('PATH_SMOOTH_AHEAD_D=0.50\n','''PATH_SMOOTH_AHEAD_D=0.50
PATH_RAW_DOOR=1.5       # 臥室側離門 1.5 m 內用規劃器原本的路徑：磨平會切過打開的門扇尾端，那裡是光達死角。關＝0
''')
rep('# B_W_ 和 D2_BIN_ 開頭的七行跟 candidate_b_weight2.env 相同（來源：後續研究/B_學習式權重）\n','# 權重來源：後續研究/B_學習式權重。夾圓柱那組（reach）只把「動作變化」調重（第五個數字），出力照原本，手才跟得上車\n')
rep('B_W_POLICY="reach=0.3934,1.6847,12.5,3.1434;','B_W_POLICY="reach=1,1.6847,1,1,10;')
rep('DR_CLOSE_VIS_MAX=0.06   #','''GRASP_FB_TICKS=1        # 抓門把時一拍算不好不直接停，跟別段一樣容許連續 3 拍。關＝0
PICK_LOST_N=2           # 連續 2 拍沒有夾力才算掉了（夾力常有 0.01 秒的瞬間變小）。關＝1
PICK_FLOW_V_RUN=0.19    # 夾圓柱時車速上限 19 cm/s，邊夾邊往下一個目標走；抓取位置照舊用 10 cm/s 選。關＝0
PICK_CYL_DEPTH=0.007    # 夾圓柱時手再伸深 3 mm（合爪時車在加速，手會落後約 3 mm）。關＝0
PICK_JB_FADE=1          # 閉爪前把「拉向計畫姿態」的力淡出：它和瞄準補償互拉，閉爪瞬間手會跳 10–20 mm。關＝0
PICK_AIM_LIM=0.006      # 瞄準補償在深度、左右方向最多 6 mm。關＝0（＝20 mm）
PICK_CLOSE_VHOLD=2      # 合爪到確認夾住之間，車只准維持或變慢。關＝0
PICK_REACH_CLEAR=0.48   # 車到站位的直線離家具 48 cm 以上才開始伸手，不會隔著桌角就伸。關＝0
DR_CLOSE_VIS_MAX=0.06   #''')
i=s.index('# ── 6. 車不停下來等手收好'); j=s.index('# ── 7. 回程關門')
s=s[:i]+'''# ── 6. 車不停下來等手（Howard 11/19「離開邊收邊走」、12/26「車停著等手…不符合移動中操作的理念」）
DR_PUSH_CLOSE=1         # 夾著筆，直接用夾爪外殼把抽屜推回去；筆等車開走後邊走邊放進車尾盒。算不出推法就自動照原流程。關＝0（下面兩行也一起拿掉）
DR_PUSH_NOLIFT=1        # 夾住筆後不先直抬、停下確認，直接走推抽屜的路線（途中每拍照樣檢查筆有沒有掉）
DR_PUSH_UP_T=1.6        # 推完抬手用 1.6 秒（0.8 秒太急，占整趟手臂急動三成）
DR_OBS_EARLY=1          # 手還在往俯視位移動就先看筆、先算夾法；到位後用最新 5 張核對再平移。關＝0（下面兩行也一起拿掉）
DR_OBS_EARLY_DQ=0.7     # 各關節離俯視位 0.7 rad 內就開始收
DR_OBS_EARLY_N=3        # 先算只要 3 張一致
DR_BIN_DIRECT=1         # （沒推抽屜時才用到）筆放進盒子後，手臂直接展開去關抽屜，不先收起來。關＝0
DR_STOW_MOVE=1          # （沒推抽屜時才用到）抽屜關好就開走，邊走邊收臂。關＝0
DC_STOW_MOVE=1          # 回程門關好、手退開就送終點，不等收臂。關＝0

'''+s[j:]
s=s.rstrip('\n')+'''
DC_SEEK_TURN=1.0        # 停在門前看不到門扇時，真的原地轉向門扇去看。關＝0
DC_UNF_PRE=1            # 手先展開到把手前 8 cm，再直線往前夾；原本直接展開到抓握位置，會橫著掃到門。關＝0
DC_UNF_QD=1.0           # 展開快一點（rad/s）。關＝0.6
DC_APP_T_MIN=3.0        # 伸手時程照「車還差多遠」重算，最短 3 秒。關＝0
DC_SWING_RAMP=2.0       # 推門的角速度改成 平順升 2 秒 → 等速 → 平順降，輪速上限不變（13.0 → 8.9 秒）。關＝0
'''
out='/tmp/claude-1000/s/234175212920/scratchpad/smooth_new.env'; open(out,'w',encoding='utf-8').write(s)
env=lambda f: dict(l.split('=',1) for l in subprocess.run(['bash','-c','env -i bash -c "set -a; . %s; set +a; env"'%f],capture_output=True,text=True).stdout.splitlines() if '=' in l and not l.startswith(('PWD','SHLVL','_=')))
E=env(out); m=open(R+'evaluation/b_weight/mission_one.sh',encoding='utf-8').read(); A=dict(x.split('=',1) for x in shlex.split(re.search(r'^  C24\) ARGS=\((.*?)\);;',m,re.M).group(1)))
P=env(R+'mission/config/%s.env'%A.pop('PRESET')); W={**P,**A}
bad=[(k,W.get(k),E.get(k)) for k in sorted(set(W)|set(E)) if W.get(k)!=E.get(k)]
print('keys',len(E),'| differences:',bad)
