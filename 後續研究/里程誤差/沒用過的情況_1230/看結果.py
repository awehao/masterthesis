import json,sys
R=[json.loads(l) for l in open('/home/howardchen/masterthesis/後續研究/里程誤差/沒用過的情況_1230/isaac/isaac.jsonl')]; low=[]
for r in R:
    j=json.load(open('/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/d2_d2w.json'%r['run'])); ev=(j['ctrl_events'] or [])+j['events']
    ps=[(e.get('past_mm'),e.get('phase')) for e in ev if e['what']=='pick_pass_slow']; low.append((round(100*(j.get('meas_clear_min') or {}).get('base',9),1),r['run']))
    if ps or not r['verdict'].startswith('OK'): print(r.get('lay'),r['seed'],r['run'],r['verdict'][:90],'放慢',ps)
print('成功',sum(r['verdict'].startswith('OK') for r in R),'／',len(R),'底盤最近',sorted(low)[:4])
