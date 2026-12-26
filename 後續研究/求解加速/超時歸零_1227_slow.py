# 超過 50 ms 的每一拍：哪一階段、分項時間各多少、是不是連續（用法 <趟號…>）
import json,sys,collections,numpy as np
M='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/d2_d2w.npz'
tot=0; S=[]; G=collections.defaultdict(list); K=collections.Counter()
for r in map(int,sys.argv[1:]):
    L=[json.loads(str(s)) for s in np.load(M%r,allow_pickle=True)['log']]; L=[e for e in L if e.get('roundtrip_ms') is not None]; tot+=len(L)
    for i,e in enumerate(L):
        G[(e.get('mode'),e.get('phase'))].append(e['roundtrip_ms'])
        if e['roundtrip_ms']>50:
            p=e.get('parts') or {}; S.append((r,i,e)); K[(e.get('mode'),e.get('phase'))]+=1
print('拍',tot,'超過 50 ms',len(S),'%.2f%%'%(100*len(S)/tot))
for k,v in K.most_common(): a=np.array(G[k]); print('  %-28s %4d／%5d 拍 p95 %.1f p99 %.1f 最大 %.1f'%(k,v,len(a),*np.percentile(a,(95,99)),a.max()))
print('--- 不是開門的')
for r,i,e in S:
    if e['mode']=='open': continue
    p=dict(e.get('parts') or {}); print(r,'拍',i,e['mode'],e.get('phase'),'來回 %.0f 算 %.0f 去 %.1f 回 %.1f'%(e['roundtrip_ms'],e['compute_ms'],e['comm_in_ms'],e['comm_out_ms']),json.dumps(p,ensure_ascii=False)[:420],[x.get('what') for x in (e.get('events') or [])][:5])
