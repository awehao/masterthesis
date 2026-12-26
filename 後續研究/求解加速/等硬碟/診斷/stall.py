# 每趟：超過 50 ms 幾拍、CPU 時間、停住等待（牆鐘−CPU）最大的幾拍與 [主動等待, 被搶走, 硬碟補頁, 新頁]
import json,sys,numpy as np
for t in sys.argv[1:]:
    L=[json.loads(str(x)) for x in np.load('/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/%s_d2w.npz'%t,allow_pickle=True)['log']]
    R=[(r['roundtrip_ms'],i,r.get('phase') or r.get('mode'),r.get('compute_ms'),r.get('cpu_ms'),r.get('nivcsw'),r.get('comm_in_ms'),r.get('comm_out_ms')) for i,r in enumerate(L) if r.get('roundtrip_ms')]
    c=np.array([a[4] for a in R if a[4]]); a=np.array([x[0] for x in R]); print('%s %d 拍 >50：%d；來回 中位 %.1f 99%% %.1f 最大 %.1f；CPU 中位 %.1f 最大 %.1f'%(t,len(R),(a>50).sum(),np.median(a),np.percentile(a,99),a.max(),np.median(c),c.max()))
    for d in sorted([(round(x[0]-x[4],1),x) for x in R if x[4]],reverse=True)[:6]: print('   等 %.1f'%d[0],d[1])
