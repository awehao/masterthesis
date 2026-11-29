"""本地 Python 模組依賴閉包（AST：所有 import／from import，含函式內延遲 import；importlib／__import__／import_with_real_ros 字串常數）。"""
import ast, os, sys, json
WS = '/home/howardchen/masterthesis'
DIRS = ['evaluation', 'evaluation/motm_b', 'evaluation/motm_dry', 'evaluation/far_dry', 'evaluation/motm_direct', 'evaluation/patches']
idx = {}
for d in DIRS:
    p = os.path.join(WS, d)
    if os.path.isdir(p):
        for f in os.listdir(p):
            if f.endswith('.py'):
                idx.setdefault(f[:-3], os.path.join(d, f))
def names(path):
    try:
        t = ast.parse(open(os.path.join(WS, path), encoding='utf-8').read())
    except Exception as e:
        print('PARSE FAIL', path, e, file=sys.stderr); return set()
    out = set()
    for n in ast.walk(t):
        if isinstance(n, ast.Import):
            for a in n.names: out.add(a.name.split('.')[0])
        elif isinstance(n, ast.ImportFrom) and n.module and n.level == 0:
            out.add(n.module.split('.')[0])
            for a in n.names: out.add(a.name)          # from pkg import mod
        elif isinstance(n, ast.Call):
            for a in n.args:
                if isinstance(a, ast.Constant) and isinstance(a.value, str) and a.value in idx:
                    out.add(a.value)
    return out
seeds = sys.argv[1:]
todo, seen = [s for s in seeds], set()
while todo:
    p = todo.pop()
    if p in seen: continue
    seen.add(p)
    for m in names(p):
        if m in idx and idx[m] not in seen:
            todo.append(idx[m])
print(json.dumps(sorted(seen), ensure_ascii=False, indent=0))
