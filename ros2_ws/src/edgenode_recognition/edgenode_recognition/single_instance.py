"""Process-wide nonblocking lock used to prevent duplicate GPU inference."""

import fcntl
import os


class SingleInstanceLock:
    def __init__(self, path):
        if not isinstance(path, str) or not path.startswith('/'):
            raise ValueError('lock path must be absolute')
        self._file = open(path, 'a+', encoding='utf-8')
        try:
            fcntl.flock(self._file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self._file.close()
            raise RuntimeError('another sign/cone inference process is active') from None
        self._file.seek(0)
        self._file.truncate()
        self._file.write(str(os.getpid()))
        self._file.flush()

    def close(self):
        if not self._file.closed:
            fcntl.flock(self._file.fileno(), fcntl.LOCK_UN)
            self._file.close()
