import sys, os, json, math, time, importlib.util, numpy as np
os.chdir('/home/howardchen/masterthesis/evaluation'); sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/evaluation/motm_b','/home/howardchen/masterthesis/evaluation/b_weight']
os.environ.update(PICK_REF_LAG='0.05', PICK_PATH='1')
def load(f,n):
    sp=importlib.util.spec_from_file_location(n,f); m=importlib.util.module_from_spec(sp); m.__dict__['__file__']='/home/howardchen/masterthesis/evaluation/door_pick_ctrl.py'; exec(compile(open(f,encoding='utf-8').read(),f,'exec'),m.__dict__); return m
S='/tmp/claude-1000/s/234175212920/scratchpad/lead/inst/'
A=load(S+'door_pick_ctrl_r2.py','r2'); B=load(S+'door_pick_ctrl.py','r3'); XO=A.XO; bg=[float(v) for v in sys.argv[2].split(',')]
R=[r_ for r_ in (json.loads(l) for l in open(sys.argv[1])) if r_.get('raw')]; sa=sb=None; out=[]; ts=[]
B._furn_ref([],None); print('家具外框數',len(B._FURN_BOX))
# 單點版與原版一致？
rng=np.random.default_rng(0); bad=0
for _ in range(400):
    p=np.array([rng.uniform(0.8,3.2),rng.uniform(2.6,5.4)]); X=[XO.from_xytheta(p[0],p[1],0.0)]; B._furn_ref(X,None); q=B._furn_push(p,None); bad+=np.hypot(X[0][0,2]-q[0],X[0][1,2]-q[1])>1e-9
print('單點推離與原版不同的點數（400 點）',bad)
for r in R:
    q=r['qp']; X=[XO.from_xytheta(x,y,q[2]) for x,y in r['raw']]; p=np.array(q[:2]); g=lambda P:(float(np.hypot(*(np.array([P[0,2],P[1,2]])-p))),math.degrees(math.atan2(P[1,2]-p[1],P[0,2]-p[0])))
    Xa,sa,_=A.ref_follow(sa,X,q,r['t'],r['umax'][0],0.05,0.05); t0=time.perf_counter(); Xb,sb,_=B.ref_follow(sb,X,q,r['t'],r['umax'][0],0.05,0.05,push=lambda c:B._furn_push(c,bg)); ts.append(time.perf_counter()-t0)
    out.append((r['t']-R[0]['t'],math.hypot(p[0]-bg[0],p[1]-bg[1]),math.degrees(math.atan2(bg[1]-p[1],bg[0]-p[0])),g(X[0]),g(X[-1]),g(Xa[-1]),g(Xb[-1])))
print('計算 ms：中位 %.2f 最大 %.2f'%(1e3*np.median(ts),1e3*max(ts)))
print('  t  離站位 站位方向 | 原視窗第一點 | 原視窗末 | 第二版 末 | 第三版 末')
for o in out[::int(sys.argv[3])]:
    if 0.05<o[1]<1.5: print('%5.2f %.2f %4.0f | %.3f %4.0f | %.3f %4.0f | %.3f %4.0f | %.3f %4.0f'%(o[0],o[1],o[2],*o[3],*o[4],*o[5],*o[6]))
