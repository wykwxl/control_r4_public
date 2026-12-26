# 功能与用途：提供联合任务和维护客户端共享的Linux控制锁，避免多个任务同时取得硬件控制权。
"""Linux advisory lock shared by the operator clients and the combined job."""
from contextlib import contextmanager
import os
from pathlib import Path
import stat


def run_dir():
    uid = os.geteuid()
    folder = Path('/run/im6014-combined') if uid == 0 else Path(f'/tmp/im6014-combined-{uid}')
    folder.mkdir(mode=0o700, exist_ok=True)
    info = folder.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != uid or info.st_mode & 0o077:
        raise OSError('联合任务目录权限或所有者异常 '+str(folder))
    return folder


@contextmanager
def control_lock(exclusive=False, directory=None):
    import fcntl
    path = (run_dir() if directory is None else directory)/'control.lock'
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    try:
        mode = fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH
        try:
            fcntl.flock(fd, mode | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise BlockingIOError('控制权已占用。联合任务请查看 combined status，人工接管先执行 combined stop。') from error
        yield
    finally:
        # A forked supervisor inherits this open file description. The last
        # close releases the lock, including on process death.
        os.close(fd)
