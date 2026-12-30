"""40 種沒用過的情況（有里程誤差）跟前兩輪、沒誤差那輪比（量法同 evaluation/b_weight/isaac_cmp.py）。"""
import json,numpy as np,math,sys
from multiprocessing import Pool
M='/home/howardchen/masterthesis/'; sys.path[:0]=[M+'evaluation/b_weight',M+'evaluation',M+'src/ammr_wholebody_mpc']
import isaac_cmp as I
B=M+'後續研究/'
S={'這輪（沒用過的 40 種）':B+'里程誤差/沒用過的情況_1230/isaac/isaac.jsonl','第二輪（看過的 40 種）':B+'里程誤差/新版整趟_第二輪_1230/isaac/isaac.jsonl','第一輪（同第二輪）':B+'里程誤差/新版整趟_1230/isaac/isaac.jsonl','沒有誤差（同第二輪）':B+'E_整機協調比較/新情況40種_1228/isaac.jsonl'}
def one(r):
    try: return I.extra(r) or {}
    except Exception as e: return {'err':repr(e)}
if __name__=='__main__':
    with Pool(6) as pool:
        for nm,f in S.items():
            R=[r for r in map(json.loads,open(f)) if r['group']=='NM']; X=pool.map(one,R); ok=[(r,x) for r,x in zip(R,X) if r['verdict'].startswith('OK')]; lo,hi=I.wilson(len(ok),len(R)); m=lambda k:float(np.median([d[k] for r,x in ok for d in (x,r) if d.get(k) is not None]))
            print(nm,'%d／%d（95%% %.0f～%.0f%%）'%(len(ok),len(R),100*lo,100*hi),'到門關好 %.0f 整趟 %.0f（%.0f～%.0f） 停著 %.1f 手臂急動 %.2f 底盤急動 %.2f 離行人最近 %.2f（最小 %.2f）'%(m('T'),m('mission_s'),min(r.get('mission_s') or x.get('mission_s') or 0 for r,x in ok),max(r.get('mission_s') or x.get('mission_s') or 0 for r,x in ok),m('still_s'),m('ja'),m('jb'),m('clr'),min(x['clr'] for r,x in ok if x.get('clr') is not None)),[x['err'] for x in X if 'err' in x][:2])
            print('   失敗',[(r['lay'],r['seed'],r['run'],r['verdict'][5:]) for r in R if not r['verdict'].startswith('OK')])
    print('Fisher 這輪對沒誤差',I.fisher(35,5,40,0),'對第二輪',I.fisher(35,5,36,4))
