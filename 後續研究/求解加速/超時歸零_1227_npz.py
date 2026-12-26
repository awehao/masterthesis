# 即時或快速模擬的整趟紀錄：每一階段控制拍的來回時間、超過 50 ms 的拍數與內容（用法 <*_d2w.npz …>）
import json,sys,collections,numpy as np
T=0; B=0
for f in sys.argv[1:]:
    L=[json.loads(str(s)) for s in np.load(f,allow_pickle=True)['log']]; L=[(i,e) for i,e in enumerate(L) if e.get('roundtrip_ms') is not None]
    a=np.array([e['roundtrip_ms'] for _,e in L]); T+=len(a); B+=int((a>50).sum())
    print('== %s：%d 拍，中位 %.1f、95%% %.1f、99%% %.1f、最大 %.1f ms，超過 50 ms %d 拍（%.2f%%）'%(f.split('/')[-1],len(a),*np.percentile(a,(50,95,99)),a.max(),(a>50).sum(),100*(a>50).mean()))
    G=collections.defaultdict(list)
    for i,e in L: G[(str(e.get('mode')),str(e.get('phase')))].append(e['roundtrip_ms'])
    for k,v in sorted(G.items(),key=lambda x:-sum(np.array(x[1])>50)):
        v=np.array(v)
        if (v>50).any() or '-a' in sys.argv: print('   %-22s %3d／%5d 拍  中位 %.1f  99%% %.1f  最大 %.1f'%('/'.join(k),(v>50).sum(),len(v),np.median(v),np.percentile(v,99),v.max()))
    for i,e in L:
        if e['roundtrip_ms']>50:
            p=e.get('parts') or {}; q=p.get('qp')
            print('     拍 %d %s/%s 來回 %.0f 算 %.0f 去 %.1f 回 %.1f %s %s'%(i,e.get('mode'),e.get('phase'),e['roundtrip_ms'],e.get('compute_ms') or -1,e.get('comm_in_ms') or -1,e.get('comm_out_ms') or -1,{k:round(v,1) for k,v in p.items() if isinstance(v,(int,float)) and k.endswith('ms')},q if q else ''),[x.get('what') for x in (e.get('events') or [])][:4])
print('合計 %d 拍，超過 50 ms %d 拍（%.3f%%）'%(T,B,100*B/max(T,1)))
