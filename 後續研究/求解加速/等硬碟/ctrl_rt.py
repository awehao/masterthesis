"""控制程式不等硬碟（12/27；都預設關）。
CTRL_LOG_BG=1：畫面輸出（紀錄檔）交給背景執行緒寫，控制拍不等硬碟。系統碟是 USB 外接碟，寫一行偶爾要等約 65 ms ⇒ 那一拍就超時。
CTRL_MLOCK=1：這個程序用過的記憶體頁鎖住，不讓系統換到硬碟（即時程式的標準做法；mlockall）。"""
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


def lock_memory(who=''):
    """MCL_ONFAULT：碰過的頁才鎖，不會把整個位址空間都載進來。失敗只印一行，照常跑。"""
    if os.environ.get('CTRL_MLOCK', '0') != '1':
        return
    try:
        import ctypes
        r = ctypes.CDLL('libc.so.6', use_errno=True).mlockall(1 | 2 | 4)
        print('[lock] %s pid %d %s' % (who, os.getpid(), 'ok' if r == 0 else 'errno %d' % ctypes.get_errno()), flush=True)
    except Exception as e:                                            # noqa: BLE001
        print('[lock] %s 失敗 %r' % (who, e), flush=True)
