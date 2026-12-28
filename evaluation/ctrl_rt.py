"""控制程式不等硬碟（12/27；都預設關）。
CTRL_LOG_BG=1：畫面輸出（紀錄檔）交給背景執行緒寫，控制拍不等硬碟。系統碟是 USB 外接碟，寫一行偶爾要等約 65 ms ⇒ 那一拍就超時。
CTRL_MLOCK=1：這個程序用過的記憶體頁鎖住，不讓系統換到硬碟（即時程式的標準做法；mlockall）。
CTRL_PRETOUCH=1：（12/28）鎖住之前先把已載入的程式庫整個讀進記憶體。只鎖「用過的頁」時，某段程式碼第一次用到要從硬碟讀，那一拍等 40–100 ms（第 810、838、897、918 趟）。"""
import os
import sys
import threading
import queue


class BgOut:
    """取代 sys.stdout／sys.stderr：write 只放進佇列；換了程序（fork 之後）自動重開自己的佇列與執行緒。"""
    encoding, errors = 'utf-8', 'replace'

    def __init__(self, fd):
        self.fd, self.pid = fd, -1

    def _start(self):
        self.pid, self.q = os.getpid(), queue.SimpleQueue()
        threading.Thread(target=self._run, args=(self.q,), daemon=True, name='bg_log').start()

    def _run(self, q):
        while True:
            x = q.get()
            if isinstance(x, threading.Event):
                x.set(); continue
            b = x.encode('utf-8', 'replace')
            while b:
                try:
                    b = b[os.write(self.fd, b):]
                except OSError:
                    break

    def write(self, s):
        if self.pid != os.getpid():
            self._start()
        self.q.put(s)
        return len(s)

    def flush(self):
        pass

    def drain(self, timeout=2.0):
        if self.pid == os.getpid():
            e = threading.Event(); self.q.put(e); e.wait(timeout)

    def fileno(self):
        return self.fd

    def isatty(self):
        return False


def bg_stdout():
    if os.environ.get('CTRL_LOG_BG', '0') != '1' or isinstance(sys.stdout, BgOut):
        return
    import atexit
    sys.stdout.flush(); sys.stderr.flush()
    sys.stdout, sys.stderr = BgOut(1), BgOut(2)
    atexit.register(lambda: (sys.stdout.drain(), sys.stderr.drain()))


def pretouch(who=''):
    """已載入的檔案映射整個讀進記憶體（madvise MADV_POPULATE_READ＝22，Linux 5.14 起）。失敗照常跑。"""
    if os.environ.get('CTRL_PRETOUCH', '0') != '1':
        return
    try:
        import ctypes
        import time
        c = ctypes.CDLL('libc.so.6', use_errno=True); c.madvise.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int]
        w, b, bad = time.perf_counter(), 0, 0
        for ln in open('/proc/self/maps').read().splitlines():
            f = ln.split(None, 5)
            if len(f) < 6 or not f[5].startswith('/') or f[1][0] != 'r' or f[5].startswith(('/dev', '/run', '/memfd')) or '(deleted)' in f[5]:
                continue
            a0, a1 = (int(x, 16) for x in f[0].split('-'))
            if c.madvise(a0, a1 - a0, 22) != 0:
                bad += 1
            else:
                b += a1 - a0
        print('[lock] %s 預讀 %.0f MB %.2f s 失敗 %d' % (who, b / 1e6, time.perf_counter() - w, bad), flush=True)
    except Exception as e:                                            # noqa: BLE001
        print('[lock] %s 預讀失敗 %r' % (who, e), flush=True)


def lock_memory(who=''):
    """MCL_ONFAULT：碰過的頁才鎖，不會把整個位址空間都載進來。失敗只印一行，照常跑。"""
    pretouch(who)
    if os.environ.get('CTRL_MLOCK', '0') != '1':
        return
    try:
        import ctypes
        r = ctypes.CDLL('libc.so.6', use_errno=True).mlockall(1 | 2 | 4)
        print('[lock] %s pid %d %s' % (who, os.getpid(), 'ok' if r == 0 else 'errno %d' % ctypes.get_errno()), flush=True)
    except Exception as e:                                            # noqa: BLE001
        print('[lock] %s 失敗 %r' % (who, e), flush=True)
