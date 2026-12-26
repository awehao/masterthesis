# 紀錄檔：車、目標點、原視窗、限制 ⇒ 為什麼慢
import json, sys, math, numpy as np
R=[json.loads(l) for l in open(sys.argv[1])]; bg=[float(x) for x in sys.argv[2].split(',')]; st=int(sys.argv[3]) if len(sys.argv)>3 else 4; t0=R[0]['t']
print('  t   離站位 | 車 x y yaw | 目標點離車 方向 | 原視窗第一點離車 方向 | 視窗末離車 方向 | 命令速度 方向 車體vx vy | 速度框 | 無手 無障礙(速度) | 避碰列 最近障礙 (離、邊距、方向、半徑)')
for r in R[::st]:
    q=r['qp']; p=np.array(q[:2]); g=lambda a:(float(np.hypot(*(np.array(a[:2])-p))),math.degrees(math.atan2(a[1]-p[1],a[0]-p[0])))
    c,s=math.cos(q[2]),math.sin(q[2]); w=lambda u:(math.hypot(u[0],u[1]),math.degrees(math.atan2(s*u[0]+c*u[1],c*u[0]-s*u[1])))
    nb=[]
    for o in r.get('nob',[])[:3]:
        d=math.hypot(o['x']-p[0],o['y']-p[1]); nb.append('%.2f/%.2f/%4.0f/%.2f%s'%(d-o.get('radius',0.0),o.get('margin',o.get('m',0.0)) or 0.0,math.degrees(math.atan2(o['y']-p[1],o['x']-p[0])),o.get('radius',0.0),'' if o.get('static') else '動'))
    a,b,e,u=g(r['X0']),g(r['raw'][0]) if r.get('raw') else (0,0),g(r['raw'][-1]) if r.get('raw') else (0,0),w(r['u'])
    print('%5.2f %5.2f | %6.3f %6.3f %5.0f | %.3f %4.0f | %.3f %4.0f | %.3f %4.0f | %.3f %4.0f %+.2f %+.2f | %.2f %.2f | %.3f %.3f | %2d %s'%(r['t']-t0,math.hypot(p[0]-bg[0],p[1]-bg[1]),p[0],p[1],math.degrees(q[2]),*a,*b,*e,*u,r['u'][0],r['u'][1],r['umax'][0],r['umax'][1],w(r['no_hand'])[0],w(r['no_obs'])[0],r['cbf'],' '.join(nb)))
