# Python 的整批記憶體回收會在任何一拍中間發生，一次停 50–100 ms ⇒ 開關 CTRL_GC_IDLE=1：控制程序與世界節點都關掉自動回收，改在每拍送出結果之後的空檔做小回收（只掃新產生的，約 1 ms）；預設 0＝原行為
# 用法 mk_gc.py <door_ahead_exec.py> <world_d2_node.py>（就地改；接在 mk.py 之後）
import sys
def ed(f, reps):
    s = open(f, encoding='utf-8').read()
    for a, b in reps:
        assert s.count(a) == 1, (f, s.count(a), a[:80]); s = s.replace(a, b)
    compile(s, f, 'exec'); open(f, 'w', encoding='utf-8').write(s); print('ok', f)
ed(sys.argv[1], [
 ("    seg_prev, s_before, cfg_prev = None, None, None\n    mode = 'grasp'\n", "    _gci, _gc_ms = os.environ.get('CTRL_GC_IDLE', '0') == '1', []         # 12/27：1＝關掉自動回收，每拍送出結果後的空檔才做小回收（整批回收一次停 50–100 ms，會落在某一拍中間）\n    if _gci:\n        _gc.disable()\n    seg_prev, s_before, cfg_prev = None, None, None\n    mode = 'grasp'\n"),
 ("        if msg is None:\n            break\n        op = msg[0]\n", "        if msg is None:\n            if _gci and _gc_ms:\n                print('[worker] gc_idle n=%d 中位 %.2f 最大 %.2f ms' % (len(_gc_ms), float(np.median(_gc_ms)), max(_gc_ms)), flush=True)\n            break\n        op = msg[0]\n"),
 ("            conn.send(('seg', out))\n", "            conn.send(('seg', out))\n            if _gci:\n                w_g = time.perf_counter(); _gc.collect(1); _gc_ms.append((time.perf_counter() - w_g) * 1e3)\n                if len(_gc_ms) % 1000 == 0:\n                    print('[worker] gc_idle n=%d 中位 %.2f 最大 %.2f ms' % (len(_gc_ms), float(np.median(_gc_ms)), max(_gc_ms)), flush=True)\n"),
])
ed(sys.argv[2], [
 ("        if getattr(self, '_gc_refreeze', False) and self.n % 1000 == 999:\n", "        if getattr(self, '_gc_idle', False) and self.n % 5 == 2:          # 12/27 CTRL_GC_IDLE：自動回收已關，拍與拍中間做小回收\n            import gc as _gc\n            _gc.collect(1)\n        if getattr(self, '_gc_refreeze', False) and self.n % 1000 == 999:\n"),
 ("        _gc.collect(); _gc.freeze()\n        w._gc_refreeze = True\n", "        _gc.collect(); _gc.freeze()\n        w._gc_refreeze = True\n        if os.environ.get('CTRL_GC_IDLE', '0') == '1':\n            _gc.disable(); w._gc_idle = True\n"),
])
