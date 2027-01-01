import json,sys,collections,numpy as np
R=[json.loads(l) for f in sys.argv[1:] for l in open(f)]; R=[r for r in R if 'err' not in r]
B0='topo@BACK=0.2,PAD=0.12:np-hr30-wz50-sha60-shz0-sp-ppT120F30-psm40-pst-psa50'; ms=sorted(dict.fromkeys(r['req'] for r in R),key=lambda m:(m!=B0,m)); legs=['start','table','drawer','door','home']
print('%-70s %s'%('方法','｜'.join(['五段合計 趟/到達/碰到人/碰到人%/撞靜物/離人<20cm','各段碰到人','時間中位(都到)','急動'])))
base={(r['name'],r['seed']):r for r in R if r['req']==B0}
for m in ms:
    T=[r for r in R if r['req']==m]; h=sum(r['hit_dyn'] for r in T); 
    P=[(r['T'],base[(r['name'],r['seed'])]['T']) for r in T if (r['name'],r['seed']) in base and r['ok'] and base[(r['name'],r['seed'])]['ok']]
    q=[(r['hit_dyn'],base[(r['name'],r['seed'])]['hit_dyn']) for r in T if (r['name'],r['seed']) in base]; print('（只有它碰到 %d、只有基準碰到 %d）'%(sum(a>b for a,b in q),sum(a<b for a,b in q)),'%-70s %d/%d/%d/%.1f%%/%d/%d  %s  時間 %.1f（同路線比基準 %+.2f） 加速度 %.3f 主動撞 %d'%(m.replace('hr30-wz50-sha60-shz0-sp-ppT120F30-psm40-pst-psa50','標準')[:70],len(T),sum(r['ok'] for r in T),h,100*h/len(T),sum(r['hit_sta'] for r in T),sum(r['clr_dyn']<0.2 for r in T),' '.join('%s %d'%(n,sum(r['hit_dyn'] for r in T if r['name']==n)) for n in legs),np.median([r['T'] for r in T if r['ok']]),np.mean([a-b for a,b in P]),np.mean([r['acc'] for r in T]),sum(r.get('hit_act',0) for r in T)))
