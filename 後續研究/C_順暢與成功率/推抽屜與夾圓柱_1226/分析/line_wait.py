import json, sys, numpy as np
rs=[641,642,643,644,645,646,648,649,650,651,652,653,654,655,656,657,658,659,662,663,664,665,666,668,669,670,671,672]
for r in rs:
    try:
        D='/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%d/'%r; ev=json.load(open(D+'d2_d2w.json'))['events']
        tl=[e['t'] for e in ev if e['what']=='pick_line_start'][0]; tc=[e['t'] for e in ev if e.get('phase')=='CLOSE'][0]; tls=1.0
        print(r,'%.2f'%(tc-tl),end=' | ')
    except Exception as x: print(r,'?',x,end=' | ')
print()
