"""夾圓柱：開始 → 抓取線 → 合爪 → 抬起的時刻，合爪時的補償量與誤差（TCP 座標 x 上下、y 左右、z 深度，mm）"""
import json,glob,sys
for f in sorted(glob.glob('/home/howardchen/masterthesis/evaluation/results/motm_direct/d2/%s*_d2w.json'%sys.argv[1])):
    ev=json.load(open(f))['events']
    g=lambda c:([e for e in ev if c(e)] or [None])[0]
    ps=g(lambda e:e['what']=='pick_start'); cl=g(lambda e:e.get('phase')=='CLOSE'); ls=g(lambda e:e['what']=='pick_line_start'); lf=g(lambda e:e['what']=='pick_lifted')
    t0=ps['t'] if ps else 0
    print('%-14s'%f.split('/')[-1][:-9], '抓取線 %s 合爪 %s 抬起 %s'%tuple('%.2f'%(e['t']-t0) if e else '—' for e in (ls,cl,lf)), '補償',cl and cl.get('aim_mm'),'誤差',cl and cl.get('err_mm'), 'n合爪',sum(1 for e in ev if e.get('phase')=='CLOSE'))
