# collect_n.py: same data collection as div_learn.py, with a copy of the controller (env NEW_CTRL)
import sys, os, importlib.util, importlib.abc
sys.path.insert(0,'/home/howardchen/masterthesis/evaluation/b_weight'); NEW=os.environ['NEW_CTRL']
class FF(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def find_spec(self, name, path, target=None):
        return importlib.util.spec_from_loader(name, self, origin=NEW) if name=='door_pick_ctrl' else None
    def create_module(self, spec): return None
    def exec_module(self, m):
        m.__file__=NEW; exec(compile(open(NEW,encoding='utf-8').read(),NEW,'exec'),m.__dict__)
sys.meta_path.insert(0,FF())
import div_learn as L
L.collect(sys.argv[2],int(sys.argv[3]))
import door_pick_ctrl as PK; assert PK.__file__==NEW and PK.REACH_CLEAR>0
