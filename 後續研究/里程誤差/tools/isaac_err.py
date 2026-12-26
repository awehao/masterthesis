#!/usr/bin/env python3
"""Isaac 里程誤差對照（E0 看一次／E1 圓柱與把手邊走邊更新／E2 只更新圓柱／E3 看一次＋雷射修正里程）：每趟的抓取誤差、成功與失敗原因、時間。
用法：env.sh A isaac_err.py <isaac.jsonl 完整路徑> [組…]（兩個格局都算）；不給組＝印全部。誤差都用 100 Hz 真值算（控制端看不到）。
  里程偏：最後一次看到 → 合爪，控制端以為的位置偏了多少（只看一次的話抓取點就差這麼多）；手差：合爪時手離真的物體中心多遠。"""
import json, os, re, sys, math, collections, subprocess, numpy as np
SELF=os.path.abspath(__file__)
M='/home/howardchen/masterthesis/evaluation/'; F=os.path.abspath(sys.argv[1])
sys.path[:0]=[M[:-1],M+'b_weight','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']; os.chdir(M)
import door_pass_ctrl as P, drawer_scene as DRS
K=P.K; B=M+'runs/m8house_d2_unified_%d/'
DRS.set_pose(*DRS.offset_pose(*[float(x) for x in os.environ.get('D2_DRAWER_TRUE','0.04,-0.02,2.0').split(',')]))
if sys.argv[1]=='--pose': print('POSE',json.dumps([[float(x) for x in DRS.handle_T(0.0)[:3,3]],[float(x) for x in DRS.PULL]])); sys.exit()   # 給自己呼叫：這個格局的把手位置與拉的方向
_E=os.path.join(os.path.dirname(M[:-1]),'後續研究/工具_快速模擬測試/env.sh')
HP=[[np.array(v) for v in json.loads(subprocess.run(['bash',_E,y,SELF,'--pose'],capture_output=True,text=True).stdout.split('POSE ')[1])] for y in 'AB']   # 兩個格局
def T(p): c,s=math.cos(p[2]),math.sin(p[2]); return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.0]])
def one(j):
    d=B%j['run']; o=dict(run=j['run'],g=j['group'],sd=j['seed'],ok=str(j.get('verdict','')).startswith('OK'),why=str(j.get('verdict',''))[:60],T=j.get('mission_s'),still=j.get('still_s'))
    try: w=open(d+'world.log',errors='ignore').read(); sup=open(d+'sup.log',errors='ignore').read(); L=np.load(d+'log.npz')['L']; r=json.load(open(d+'result.json'))
    except Exception as e: o['缺']=repr(e)[:60]; return o   # noqa: E701
    lo=json.load(open(d+'odo.json'))['log'] if os.path.exists(d+'odo.json') else None; lo=np.array(lo) if lo else None
    rel=lambda t: (lambda x: T(x[4:7])@np.linalg.inv(T(x[1:4])))(lo[min(np.searchsorted(lo[:,0],t),len(lo)-1)])
    def off(p,a,b): p=np.r_[p[:2],1.0]; return np.zeros(2) if lo is None else 1000*(np.linalg.inv(rel(b))@rel(a)@p-p)[:2]
    ph=lambda i: re.search(r'"t": ([\d.]+), "n": \d+, "what": "pick_phase"[^\n]*?"phase": "CLOSE"',w[i:]) if i>=0 else None
    hand=lambda t: K.fk(L[min(np.searchsorted(L[:,0],t),len(L)-1)][1:10],'link_tcp'); first=lambda pat,s: (lambda m: float(m.group(1)) if m else None)(re.search(pat,s))
    m=ph(w.find('"what": "pick_start"')); C=(r.get('cyl') or {}).get('xy0')
    if m and C:
        tc=float(m.group(1)); te=first(r'\{"t": ([\d.]+), "what": "pick_estimate"',sup) or tc-13; H=hand(tc); z=H[:2,2]/np.hypot(*H[:2,2]); e=1000*(H[:2,3]-np.array(C[:2])); o['cyl']=[float(np.hypot(*off(C,te,tc))),float(e@[-z[1],z[0]]),float(e@z)]
    m=ph(w.find('"what": "pick_dr_start"'))
    if m:
        tc=float(m.group(1)); tv=first(r'\{"t": ([\d.]+), "what": "dr_handle_vision"',sup) or tc-8; h=hand(tc)[:3,3]; H0,U=min(HP,key=lambda x: np.linalg.norm(h-x[0])); V=np.cross([0,0,1.0],U); e=1000*(h-H0); o['hdl']=[float(np.hypot(*off(H0,tv,tc))),float(e@U),float(e@V)]
    o['retry']=len(re.findall('"phase": "CLOSE", "retry"',w)); o['upd']=len(re.findall('"what": "pick_upd",',sup))
    x=[l for l in w.splitlines() if re.search('"what": "(pick_stop|abort|dr_abort|pick_refused)',l)]; o['last']='' if o['ok'] or not x else x[-1][:220]
    return o
R=[json.loads(x) for x in open(F)]; G=sys.argv[2:]; R=[one(j) for j in R if (not G or j['group'] in G) and j.get('run')]
f=lambda v,n=1: '-' if v is None else '%.*f'%(n,v)
print('| 趟 | 組 | 種子 | 結果 | 整趟 s | 圓柱：里程偏 | 手差 左右／前後 | 把手：里程偏 | 手差 前後／沿桿 | 重抓 | 更新 |\n|---|---|---|---|---|---|---|---|---|---|---|')
for o in R:
    c,h=o.get('cyl'),o.get('hdl'); print('| %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |'%(o['run'],o['g'],o['sd'],'成功' if o['ok'] else o['why'],f(o['T']),f(c and c[0]),'-' if not c else '%.1f／%.1f'%tuple(c[1:]),f(h and h[0]),'-' if not h else '%.1f／%.1f'%tuple(h[1:]),o.get('retry','-'),o.get('upd','-')))
    if o.get('last'): print('    ',o['last'])
D=collections.defaultdict(list); [D[o['g']].append(o) for o in R]; q=lambda x: '-' if not x else '%.1f（最大 %.1f）'%(np.median(x),max(x))
print('\n| 組 | 成功 | 圓柱手差 mm | 把手前後差 mm | 把手沿桿差 mm | 整趟 s（成功趟中位） |\n|---|---|---|---|---|---|')
for g,X in D.items(): print('| %s | %d/%d | %s | %s | %s | %s |'%(g,sum(o['ok'] for o in X),len(X),q([math.hypot(*o['cyl'][1:]) for o in X if 'cyl' in o]),q([abs(o['hdl'][1]) for o in X if 'hdl' in o]),q([abs(o['hdl'][2]) for o in X if 'hdl' in o]),f(float(np.median([o['T'] for o in X if o['ok'] and o['T']])) if any(o['ok'] for o in X) else None)))
