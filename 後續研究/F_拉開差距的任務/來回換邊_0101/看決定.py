import json,sys,numpy as np
for a in sys.argv[1:]:
    r,tc=a.split(':'); tc=float(tc); d='evaluation/runs/m8house_d2_unified_%s/'%r; j=json.load(open(d+'d2_d2w.json')); off=8.01
    E=[e for e in j['events'] if str(e.get('what','')).startswith('yield') and e.get('t_ys') is not None and tc-10<=e['t_ys']+off<=tc+.5]; print('==',r)
    L=np.load(d+'log.npz')['L']
    for e in E:
        T=e['t_ys']+off; i=min(np.searchsorted(L[:,0],T),len(L)-1); print('  %.1f 車(%.2f,%.2f) %s %s J %s 方向 %s 人 %s'%(T-tc,L[i,1],L[i,2],'交回' if 'release' in e['what'] else '介入',e.get('cls'),e.get('Js'),e.get('d'),[[round(v,1) for v in g] for g in e.get('gm',[])]))
