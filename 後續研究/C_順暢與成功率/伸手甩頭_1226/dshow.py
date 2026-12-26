import json,sys,numpy as np
R=[json.loads(l) for l in open(sys.argv[1])]; bg=[float(x) for x in sys.argv[2].split(',')]; wr=lambda x:(x+np.pi)%(2*np.pi)-np.pi; t0=R[0]['t']
print('  t   離站位 | 車頭 導引0 導引5 末 | 位置落後(前,左) | 手差(近端 mm) 手差(末端) | 轉速 命令 無手 無手姿態 無關節姿勢 無障礙 | wp wq bp')
for r in R[::int(sys.argv[3]) if len(sys.argv)>3 else 8]:
    q=r['qp']; c,s=np.cos(q[2]),np.sin(q[2]); e=np.array(r['X0'][:2])-q[:2]; f=(c*e[0]+s*e[1],-s*e[0]+c*e[1])
    print('%5.2f %5.2f | %6.1f %6.1f %6.1f %6.1f | %+.3f %+.3f | %4.0f %4.0f | %+.2f %+.2f %+.2f %+.2f %+.2f | %.0f %.1f %.2f vxy %.2f %.2f'%(r['t']-t0,np.hypot(q[0]-bg[0],q[1]-bg[1]),np.degrees(q[2]),np.degrees(r['X0'][2]),np.degrees(r['X5'][2]),np.degrees(r['XN'][2]),*f,1e3*np.linalg.norm(np.array(r['T0'])-r['tcp']),1e3*np.linalg.norm(np.array(r['TN'])-r['tcp']),r['u'][2],r['no_hand'][2],r['no_rot'][2],r['no_post'][2],r['no_obs'][2],r['wp'],r['wq'],r['bp'],r['u'][0],r['u'][1]))
