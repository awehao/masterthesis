# 合爪到確認夾住（0.9 s）手相對圓柱滑了多少：沿伸手方向、左右（mm，最大）；每個格局各版本一欄
import json, os, sys, numpy as np
F='/tmp/claude-1000/s/234175212920/scratchpad/div/first/'; V=sys.argv[1:] or ['C24','C25','C25h']; D={}
for g in V:
    if not os.path.exists(F+g+'.jsonl'): continue
    for l in open(F+g+'.jsonl'):
        r=json.loads(l)
        if r.get('k')!=0 or r.get('t_close') is None: continue
        f=F+'scenes_%s/Z_%d.npz'%(g,r['i'])
        if not os.path.exists(f): continue
        Z=np.load(f,allow_pickle=True)['Z']; T=r['t_close']; m=(Z[:,0]>=T)&(Z[:,0]<=T+0.9); v=Z[(Z[:,0]>=T-0.05)&(Z[:,0]<=T+0.9)]; a=np.abs(np.diff(v[:,7:9],axis=0)).max() if v.shape[1]>8 else np.nan
        D.setdefault(r['i'],{})[g]=(np.abs(Z[m,1]).max(),np.abs(Z[m,2]).max(),r.get('short') or 0,r['T_all'] or np.nan,r['ja'],r['jb'],r['t_close'],r.get('t_bm') or np.nan)
ids=[i for i in sorted(D) if all(g in D[i] for g in V)]; print('格局  '+'   '.join('%-22s'%g for g in V)+'（沿伸手方向、左右 mm；最後差多少）')
for i in ids: print('%4d  '%i+'   '.join('%5.1f %5.1f (%4.1f)      '%D[i][g][:3] for g in V))
for k,nm in ((0,'沿伸手方向 mm'),(1,'左右 mm'),(3,'整段 s'),(4,'手臂急動'),(5,'底盤急動'),(6,'到合爪 s'),(7,'到抬起 s')): print('%-10s'%nm,'  '.join('%s 平均 %.2f 最差 %.2f'%(g,np.nanmean([D[i][g][k] for i in ids]),np.nanmax([D[i][g][k] for i in ids])) for g in V))
