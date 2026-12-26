# rescue_n.py (uses a copy of the controller, env NEW_CTRL) <out.jsonl> <layout> <tag>: same as rescue.py, but the hand starts to reach only once the straight line from the car to the grasp stand is clear of furniture
import sys, os, json, math, time
sys.path.insert(0,'/home/howardchen/masterthesis/evaluation/b_weight')
import importlib.util, importlib.abc
NEW=os.environ['NEW_CTRL']
class FF(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, name, path, target=None):
        return importlib.util.spec_from_loader(name, self, origin=NEW) if name=='door_pick_ctrl' else None
    def create_module(self, spec): return None
    def exec_module(self, m):
        m.__file__=NEW; exec(compile(open(NEW,encoding='utf-8').read(),NEW,'exec'),m.__dict__)
sys.meta_path.insert(0,FF())
import numpy as np, div_ceiling as D
ONLY=os.environ.get('RS_ONLY')      # 'north-1' = one option only
out,i,tag=sys.argv[1],int(sys.argv[2]),sys.argv[3]; Y,CR,cx=D.load(i); PK=Y.C.PK; assert PK.__file__==NEW and hasattr(PK,'REACH_CLEAR'); print('REACH_CLEAR',PK.REACH_CLEAR)
c=np.array(cx['cyl']); st=np.r_[np.array(cx['start'],float),math.atan2(c[1]-cx['start'][1],c[0]-cx['start'][0])]; seen=set(); R=[]
for cd in D.cands(CR,c,st,np.array(cx['goal'],float),0.10):
    if (cd['side'],cd['sg']) in seen: continue
    seen.add((cd['side'],cd['sg'])); t=time.time()
    if ONLY and ONLY!='%s%+d'%(cd['side'],cd['sg']): continue
    if os.environ.get('RS_DUMP'): os.environ['DIV_DUMP']='%s_%s%+d.npz'%(os.environ['RS_DUMP'],cd['side'],cd['sg'])
    try: o=D.sim(Y,CR,cx,cd)
    except Exception as x:
        import traceback; o=dict(end='例外 '+repr(x)[:100],tb=traceback.format_exc()[-300:])
    R.append(dict(i=i,tag=tag,side=cd['side'],sg=cd['sg'],kh=cd['kh'],cost=round(cd['cost'],3),wall=round(time.time()-t,1),**o))
open(out,'a').write(''.join(json.dumps(r,ensure_ascii=False,default=float)+'\n' for r in R))
