# 用紀錄（車的位置、原視窗、速度框）重放目標點：第一版 vs 第二版，看目標點在車子的哪個方向（只看幾何，不重解）
import sys, os, json, math, importlib.util, numpy as np
os.chdir('/home/howardchen/masterthesis/evaluation'); sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/b_weight']
os.environ.update(PICK_REF_LAG='0.05')
def load(f,n):
    sp=importlib.util.spec_from_file_location(n,f); m=importlib.util.module_from_spec(sp); m.__dict__['__file__']='/home/howardchen/masterthesis/evaluation/door_pick_ctrl.py'; exec(compile(open(f,encoding='utf-8').read(),f,'exec'),m.__dict__); return m
S='/tmp/claude-1000/s/234175212920/scratchpad/lead/inst/'
A=load(S+'door_pick_ctrl_r1.py','r1'); B=load(S+'door_pick_ctrl.py','r2'); XO=A.XO
R=[r_ for r_ in (json.loads(l) for l in open(sys.argv[1])) if r_.get('raw')]; sa=sb=None; out=[]
for r in R:
    q=r['qp']; X=[XO.from_xytheta(x,y,q[2]) for x,y in r['raw']]; p=np.array(q[:2]); g=lambda P:(float(np.hypot(*(np.array([P[0,2],P[1,2]])-p))),math.degrees(math.atan2(P[1,2]-p[1],P[0,2]-p[0])))
    Xa,sa,_=A.ref_follow(sa,X,q,r['t'],r['umax'][0],0.05,0.05); Xb,sb,_=B.ref_follow(sb,X,q,r['t'],r['umax'][0],0.05,0.05); out.append((r['t']-R[0]['t'],r['umax'][0],g(X[0]),g(Xa[0]),g(Xb[0]),g(Xa[-1]),g(Xb[-1]),math.degrees(math.atan2(math.sin(q[2])*r['u'][0]+math.cos(q[2])*r['u'][1],math.cos(q[2])*r['u'][0]-math.sin(q[2])*r['u'][1]))))
print('  t   框 | 原視窗第一點 | 第一版 | 第二版 | 視窗末 第一版 | 第二版 | 車走的方向')
for o in out[::int(sys.argv[2])]: print('%5.2f %.2f | %.3f %4.0f | %.3f %4.0f | %.3f %4.0f | %.3f %4.0f | %.3f %4.0f | %4.0f'%(o[0],o[1],*o[2],*o[3],*o[4],*o[5],*o[6],o[7]))
