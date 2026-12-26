import json, collections, numpy as np
held=lambda o: bool(o.get('t_bm') is not None and o.get('short',99)<=5.5 and (o.get('lat_in') or 0.0)<=10.0); ok=lambda r:r['end']=='ok' and held(r)
O='/home/howardchen/masterthesis/後續研究/B_學習式權重/分工做得成_1226/'
def L(f):
    try: return [json.loads(l) for l in open(O+f)]
    except FileNotFoundError: return []
A,B=L('options.jsonl'),L('options_修正後.jsonl'); I={r['i'] for r in B if r.get('meta')==1}; print('重測完 %d 種格局'%len(I))
def by(R,t):
    d=collections.defaultdict(list)
    for r in R:
        if r.get('meta')!=1 and r['i'] in I and (t is None or r['typ']==t): d[r['i']].append(r)
    return d
for t,n in (('edge','沿桌邊（底盤選位會挑的）'),('wide','放寬（停下來、斜著經過）')):
    a,b=by(A,t),by(B,t); x=[r for v in a.values() for r in v]; y=[r for v in b.values() for r in v]
    print('%s：每一次嘗試 修前 %d/%d（%.0f%%）→ 修後 %d/%d（%.0f%%）'%(n,sum(map(ok,x)),len(x),100*np.mean([ok(r) for r in x]) if x else 0,sum(map(ok,y)),len(y),100*np.mean([ok(r) for r in y]) if y else 0))
    if t=='edge':
        f=lambda d:[ok(min(v,key=lambda r:r['cost'])) for v in d.values()]; print('   底盤選位挑的那一個：修前 %d/%d → 修後 %d/%d；至少一個成功：修前 %d → 修後 %d'%(sum(f(a)),len(a),sum(f(b)),len(b),sum(any(map(ok,v)) for v in a.values()),sum(any(map(ok,v)) for v in b.values())))
        K={(r['i'],r['side'],r['sg']):r for r in x}; d=[r['T_all']-K[r['i'],r['side'],r['sg']]['T_all'] for r in y if ok(r) and (r['i'],r['side'],r['sg']) in K and ok(K[r['i'],r['side'],r['sg']])]; print('   修前修後都成功的 %d 次：修後平均差 %.2f 秒（中位 %.2f）'%(len(d),np.mean(d) if d else 0,np.median(d) if d else 0)); lost=[k for k,r in K.items() if ok(r) and any((q['i'],q['side'],q['sg'])==k and not ok(q) for q in y)]; print('   修前成功、修後失敗',lost)
        g=[]; h=[]
        for i,v in b.items():
            z=[r for r in v if ok(r)]; r0=min(v,key=lambda r:r['cost'])
            if z and ok(r0): g.append(r0['T_all']-min(r['T_all'] for r in z))
        print('   選位挑的比同格局最快的沿桌邊慢 %.2f 秒（最大 %.1f）'%(np.mean(g) if g else 0,max(g) if g else 0))
    print('   修後失敗的樣子',collections.Counter(('沒夾好' if r['end']=='ok' else r['end'][:30]) for r in y if not ok(r)).most_common(5))
a,b=by(B,'edge'),by(B,None); s=sum(any(map(ok,v)) for v in b.values()); g=[]
for i,v in b.items():
    e=[r for r in a.get(i,[])]; z=[r for r in v if ok(r)]
    if e and z:
        r0=min(e,key=lambda r:r['cost'])
        if ok(r0): g.append(r0['T_all']-min(r['T_all'] for r in z))
print('所有做法裡至少一個成功：%d/%d 種；選位挑的比所有做法裡最快的慢 %.2f 秒（%d 種）；沒有沿桌邊可選的格局 %d 種，其中放寬後成功 %d'%(s,len(b),np.mean(g) if g else 0,len(g),sum(i not in a for i in b),sum(any(map(ok,v)) for i,v in b.items() if i not in a)))
