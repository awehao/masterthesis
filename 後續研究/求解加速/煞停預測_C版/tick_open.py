# 快速模擬／Isaac 一趟：開門每一步從送出狀態到收到命令的時間（用法 tick_open.py <d2w.npz>…）
import json,sys,numpy as np
for f in sys.argv[1:]:
    try: L=np.load(f,allow_pickle=True)['log']
    except Exception as e: print(f.split('/')[-1],'缺',str(e)[:60]); continue
    G={}
    for s in L:
        e=json.loads(str(s)); t=e.get('roundtrip_ms')
        if t is None: continue
        G.setdefault(str(e.get('mode')),[]).append(t)
    for k in ('grasp','open','pass'):
        if k in G: a=np.array(G[k]); print('%-22s %-6s %4d 步  中位 %5.1f  95%% %5.1f  99%% %5.1f  最大 %5.1f  超過 50 ms %4.1f%%'%(f.split('/')[-1][:22],k,len(a),*np.percentile(a,(50,95,99)),a.max(),100*(a>50).mean()))
