# test only: a Python process started with this folder on PYTHONPATH loads the copies named by NEW_CTRL (door_pick_ctrl) and NEW_MODS (name=path,name=path) instead of the installed modules
import os, sys, importlib.util, importlib.abc
NEW = {}
if os.environ.get('NEW_CTRL'):
    NEW['door_pick_ctrl'] = os.environ['NEW_CTRL']
for it in (os.environ.get('NEW_MODS') or '').split(','):
    if '=' in it:
        NEW[it.split('=', 1)[0]] = it.split('=', 1)[1]
if NEW:
    class FF(importlib.abc.MetaPathFinder, importlib.abc.Loader):
        def find_spec(self, name, path, target=None):
            return importlib.util.spec_from_loader(name, self, origin=NEW[name]) if name in NEW else None
        def create_module(self, spec):
            return None
        def exec_module(self, m):
            f = NEW[m.__name__]; m.__file__ = f; exec(compile(open(f, encoding='utf-8').read(), f, 'exec'), m.__dict__)
    sys.meta_path.insert(0, FF())
# main scripts: NEW_MAIN="b_d2_node.py=/path/copy.py,..." ⇒ restart this interpreter on the copy (same process id); the original folder stays importable
_nm = dict(it.split('=', 1) for it in (os.environ.get('NEW_MAIN') or '').split(',') if '=' in it)
if _nm and len(getattr(sys, 'orig_argv', [])) > 1:
    _a = list(sys.orig_argv); _hit = False
    for _i in range(1, len(_a)):
        _b = os.path.basename(_a[_i])
        if _b in _nm and os.path.abspath(_a[_i]) != os.path.abspath(_nm[_b]):
            _d = os.path.dirname(os.path.abspath(_a[_i])); os.environ['PYTHONPATH'] = os.environ.get('PYTHONPATH', '') + ':' + _d; _a[_i] = _nm[_b]; _hit = True; break
        if not _a[_i].startswith('-'): break
    if _hit:
        sys.stderr.write('[hook] %s\n' % _a[_i]); sys.stderr.flush(); os.execv(sys.executable, [sys.executable] + _a[1:])
