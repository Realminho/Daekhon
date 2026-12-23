"""One OS-backed ChargerApp transaction lock for WebUI and Adapter processes."""
import errno
import os
import tempfile
import threading
import time
from pathlib import Path


class ChargerTransactionLock:
    def __init__(self, path=None):
        self.path = Path(path or Path(tempfile.gettempdir()) / 'seer-charger-transaction-v44.lock')
        self._local = threading.Lock()
        self._file = None

    def acquire(self, blocking=True, timeout=-1):
        if not blocking and timeout != -1:
            raise ValueError('timeout is incompatible with nonblocking acquire')
        until = None if timeout < 0 else time.monotonic() + timeout
        acquired = self._local.acquire(True, timeout) if blocking else self._local.acquire(False)
        if not acquired:
            return False
        stream = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            stream = self.path.open('a+b')
            if stream.seek(0, os.SEEK_END) == 0:
                stream.write(b'0'); stream.flush()
            while True:
                stream.seek(0)
                try:
                    if os.name == 'nt':
                        import msvcrt
                        msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
                    else:
                        import fcntl
                        fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                    self._file = stream
                    return True
                except OSError as exc:
                    if exc.errno not in (errno.EACCES, errno.EAGAIN, errno.EDEADLK):
                        raise
                    if not blocking or until is not None and time.monotonic() >= until:
                        stream.close(); self._local.release()
                        return False
                    time.sleep(.02)
        except BaseException:
            if stream is not None: stream.close()
            self._local.release()
            raise

    def release(self):
        stream = self._file
        if stream is None: raise RuntimeError('release unlocked charger transaction')
        self._file = None
        try:
            stream.seek(0)
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                import fcntl
                fcntl.flock(stream.fileno(), fcntl.LOCK_UN)
        finally:
            stream.close(); self._local.release()

    def locked(self):
        return self._local.locked()

    def __enter__(self):
        self.acquire(); return self

    def __exit__(self, *args):
        self.release()
