# 換邊的那一刻：照「不換邊有優惠」的規則（代價×0.75−0.3），原本那邊本來該贏嗎？（只看一位行人的情形，兩個代價一一對應）
import json,collections
C=collections.Counter(); ex=[]
for D in ('任務甲_考試','任務甲_第二次比較'):
    for k in ('new','stop','holistic','rl'):
        for l in open(f'後續研究/F_拉開差距的任務/{D}/{k}/isaac.jsonl'):
            r=json.loads(l)
            try: E=[e for e in json.load(open('evaluation/runs/m8house_d2_unified_%s/d2_d2w.json'%r['run']))['events'] if str(e.get('what','')).startswith('yield_topo')]
            except Exception: continue
            last={}
            for e in E:
                if 'release' in e['what']: last={}; continue
                cl=e.get('cls') or 'N'; J=e.get('Js') or []
                now={} if cl=='N' else {c[:-1]:c[-1] for c in cl.split(',')}
                fl=[i for i in now if i in last and last[i]!=now[i]]
                if fl:
                    if len(now)==1 and len(J)==2:
                        o=J[0] if last[fl[0]]=='-' else J[1]; n=J[1] if last[fl[0]]=='-' else J[0]
                        w='原本那邊加優惠後該贏' if o<500 and o*.75-.3<n else '真的差很多才換'; C[w]+=1; C[('兩邊代價一樣（同一條走法，只是名稱變）' if abs(o-n)<.05 else '兩邊代價不同')+'｜'+w]+=1
                        if len(ex)<8: ex.append((r['run'],e['t_ys'],last[fl[0]]+'→'+now[fl[0]],J))
                    else: C['兩位行人，不分析']+=1
                last={**last,**now}
print(dict(C)); print(ex)
