# 就地修改 door_ahead_exec.py 與 world_d2_node.py：CTRL_LOG_BG、CTRL_MLOCK（在 ctrl_rt.py，都預設 0），每拍另記 CPU 時間與 [主動等待, 被搶走, 從硬碟補頁, 新頁] 次數。用法 mk_rt.py <door_ahead_exec.py> <world_d2_node.py>
import sys
def ed(p, reps):
    s = open(p, encoding='utf-8').read()
    for a, b in reps:
        assert s.count(a) == 1, (p, s.count(a), a[:90]); s = s.replace(a, b)
    compile(s, p, 'exec'); open(p, 'w', encoding='utf-8').write(s); print('ok', p)
ed(sys.argv[1], [
    ("import json\nimport math\n", "import json\nimport math\nimport resource as _RU\n"),
    ("\ndef _worker(conn,", "\ndef _ru_diff(a):\n    b = _RU.getrusage(_RU.RUSAGE_THREAD)\n    return [b.ru_nvcsw - a.ru_nvcsw, b.ru_nivcsw - a.ru_nivcsw, b.ru_majflt - a.ru_majflt, b.ru_minflt - a.ru_minflt]\n\n\ndef _worker(conn,"),
    ("    seg_prev, s_before, cfg_prev = None, None, None\n    mode = 'grasp'\n    k_tick, k_open = 0, 0\n", "    import ctrl_rt as _RT\n    _RT.bg_stdout(); _RT.lock_memory('控制')                              # 12/27：控制拍不等硬碟（CTRL_LOG_BG、CTRL_MLOCK，預設關）\n    seg_prev, s_before, cfg_prev = None, None, None\n    mode = 'grasp'\n    k_tick, k_open = 0, 0\n"),
    ("        w_start = time.perf_counter()\n        try:\n", "        w_start = time.perf_counter()\n        c_start, r_start = time.thread_time(), _RU.getrusage(_RU.RUSAGE_THREAD)   # 診斷：本拍 CPU 時間、等待與缺頁次數\n        try:\n"),
    ("w_done=time.perf_counter(), mode=mode, bind=bind, events=events, parts=parts,", "w_done=time.perf_counter(), cpu_ms=round((time.thread_time() - c_start) * 1e3, 2), nivcsw=_ru_diff(r_start), mode=mode, bind=bind, events=events, parts=parts,"),
    ("rec.update(stop=o.get('stop'), phase=o.get('phase'))\n                self.events += ", "rec.update(stop=o.get('stop'), phase=o.get('phase'), cpu_ms=o.get('cpu_ms'), nivcsw=o.get('nivcsw'))\n                self.events += "),
])
ed(sys.argv[2], [("def main():\n    rclpy.init()\n", "def main():\n    import ctrl_rt as _RT\n    _RT.bg_stdout(); _RT.lock_memory('世界節點')                          # 12/27：不等硬碟（CTRL_LOG_BG、CTRL_MLOCK，預設關）\n    rclpy.init()\n")])
