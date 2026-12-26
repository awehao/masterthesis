#!/usr/bin/env python3
# install the tested files into the project (each: write next to the target, keep the mode, os.replace); every new behaviour is behind a switch that is off by default
import os, shutil, hashlib, sys, ast
R='/home/howardchen/masterthesis/'; S='/tmp/claude-1000/s/234175212920/scratchpad/'
F=[('evaluation/drawer_push.py',S+'v3/drawer_push.py'),
   ('evaluation/door_drawer_ctrl.py',S+'v3/door_drawer_ctrl.py'),
   ('evaluation/door_close_ctrl.py',S+'v3/door_close_ctrl.py'),
   ('evaluation/motm_b/b_d2_node.py',S+'v3/b_d2_node.py')]
h=lambda p: hashlib.sha256(open(p,'rb').read()).hexdigest()[:8] if os.path.exists(p) else '-'
def put(dst, data, src_mode=None):
    t=dst+'.new_tmp'; open(t,'wb').write(data)
    if os.path.exists(dst): shutil.copymode(dst,t)
    os.replace(t,dst)
dry='--go' not in sys.argv
B=S+'install_backup2/'; os.makedirs(B,exist_ok=True)
for d,s in F:
    ast.parse(open(s,encoding='utf-8').read()); print('%-42s %s -> %s'%(d,h(R+d),h(s)))
p=R+'evaluation/b_weight/mission_one.sh'; L=open(p,encoding='utf-8').read().split('\n'); i=[k for k,l in enumerate(L) if l.startswith('  C23) ')][0]; a,_=L[i].split(');;',1)
assert not any(l.startswith('  C24) ') for l in L)
c24=a.replace('  C23) ','  C24) ',1)+' DR_OBS_EARLY_DQ=0.7 DR_OBS_EARLY_N=3 DR_PUSH_NOLIFT=1 DR_PUSH_UP_T=1.6 DC_UNF_PRE=1 DC_UNF_QD=1.0 DC_APP_T_MIN=3.0 DC_SWING_RAMP=2.0'
L[i+1:i+1]=[c24+');;   # 12/26 晚 同 C23，再少一點車停著等手的時間：夾住筆不先抬 10 cm 停下確認、推完抬手放慢（急動）、關門前手先展開到把手前 8 cm（不會掃到門）且用 1.0 rad/s、伸手時程照剩下的距離、推門平順起步後等速']
if dry: print('dry run; C24 tail:',c24[-330:]); sys.exit(0)
for d,s in F:
    if os.path.exists(R+d): shutil.copy2(R+d,B+d.replace('/','__'))
    put(R+d,open(s,'rb').read())
shutil.copy2(p,B+'mission_one.sh'); put(p,'\n'.join(L).encode())
print('installed'); [print('  ',d,h(R+d)) for d,_ in F]
