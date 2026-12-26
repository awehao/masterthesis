#!/usr/bin/env python3
# install: reach reference + grasp choice + handle-anchored base position (supervisor) + quick-simulation leaf distance; group C25 = C24 + four switches. everything is off by default. dry run unless --go
import os, shutil, hashlib, sys, ast
R='/home/howardchen/masterthesis/'; S='/tmp/claude-1000/s/234175212920/scratchpad/'
sup=open(S+'sup/b_d2_node.py',encoding='utf-8').read(); live='/home/howardchen/masterthesis/evaluation/motm_b/b_d2_node.py'
assert sup.count("os.path.dirname(os.path.dirname('%s'))"%live)==1
sup=sup.replace("os.path.dirname(os.path.dirname('%s'))"%live,"os.path.dirname(os.path.dirname(os.path.abspath(__file__)))"); assert live not in sup
open(S+'sup/b_d2_node.py.inst','w',encoding='utf-8').write(sup)
F=[('evaluation/door_pick_ctrl.py',S+'lead/inst/door_pick_ctrl.py','00ae8993'),('evaluation/cyl_reach_map.py',S+'lead/inst/cyl_reach_map.py','e4f2767c'),
   ('evaluation/motm_b/b_d2_node.py',S+'sup/b_d2_node.py.inst','78db06d9'),('evaluation/motm_dry/stub_isaac_d2.py',S+'sup/stub_isaac_d2.py.inst','66433645')]
ADD=' PICK_REF_LAG=0.05 PICK_REACH_LEAD=0.15 PICK_SEL_ENV=0.04 D2_APP_REL=1'
h=lambda p: hashlib.sha256(open(p,'rb').read()).hexdigest()[:8] if os.path.exists(p) else '-'
def put(dst, data):
    t=dst+'.new_tmp'; open(t,'wb').write(data)
    if os.path.exists(dst): shutil.copymode(dst,t)
    os.replace(t,dst)
B=S+'install_backup4/'; os.makedirs(B,exist_ok=True)
for d,s,old in F:
    ast.parse(open(s,encoding='utf-8').read()); print('%-36s %s -> %s%s'%(d,h(R+d),h(s),'' if h(R+d)==old else '   *** installed file changed since the copy was made ***')); assert h(R+d)==old
p=R+'evaluation/b_weight/mission_one.sh'; L=open(p,encoding='utf-8').read().split('\n'); assert not any(l.startswith('  C25) ') for l in L); i=[k for k,l in enumerate(L) if l.startswith('  C24) ')][0]; a,_=L[i].split(');;',1)
L[i+1:i+1]=[a.replace('  C24) ','  C25) ',1)+ADD+');;   # 12/26 深夜 同 C24，修三個問題：伸手夾圓柱前底盤的目標點不能跑到車子前面太遠（車頭不再亂甩、手臂急動少一半以上）、手的目標最多領先車身 15 cm；手爪正放離桌面太近就比較翻面那組（Isaac 第 691 趟擦邊中止）；開門停位綁在把手的最新量測上（定位修正幾公分時停位不再跟著偏）']
print('C25 tail:',L[i+1].split(');;')[0][-190:])
e=R+'mission/config/fast_stub.env'; E=open(e,encoding='utf-8').read(); assert 'STUB_LEAF_NEAR' not in E
E2=E.rstrip('\n')+'\n# 12/26 深夜：門扇看不看得到，照實際深度相機判（多個高度、最近 0.28 m）；原本一定要看到 1.0 m 高、0.4 m 以外，停在門扇前就當作看不到\nSTUB_LEAF_Z=1\nSTUB_LEAF_NEAR=0.28\n'
print('fast_stub.env tail:\n'+'\n'.join(E2.split('\n')[-8:]))
if '--go' not in sys.argv: print('dry run'); sys.exit(0)
for d,s,_ in F:
    shutil.copy2(R+d,B+d.replace('/','__')); put(R+d,open(s,'rb').read())
shutil.copy2(p,B+'mission_one.sh'); put(p,'\n'.join(L).encode()); shutil.copy2(e,B+'fast_stub.env'); put(e,E2.encode()); print('installed',[h(R+d) for d,_,_ in F])
