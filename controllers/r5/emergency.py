"""R5 motor software stop. Shared interlocks for local and paired G20 reset."""
from contextlib import contextmanager
import os
import hashlib
import stat
from pathlib import Path
import socket
import subprocess
import time

from coordination.ownership import control_lock

# Outside the upload tree and the hardware calibration directory. The executor
# checks this same non-configurable path before transmitting live frames.
LATCH = Path('/var/lib/im6014-r5-motor-stop')
MUTEX = '/run/im6014-r5-motor-stop.lock'
SERVO = '/run/im6014-R5.sock'
UNIT = 'im6014-r5-servo.service'


def status():
    try:
        LATCH.lstat()
        locked = True
    except FileNotFoundError:
        locked = False
    except OSError:
        locked = None
    return dict(revision=1, latched=locked)


def require_clear():
    if status()['latched'] is not False:
        raise RuntimeError('电机软急停已锁定或状态不可读，禁止启动和推进。请在板端核对 emergency-status')


@contextmanager
def _lock(path, *, wait=False):
    import fcntl
    fd = os.open(path, os.O_CREAT | os.O_WRONLY | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | (0 if wait else fcntl.LOCK_NB))
        yield
    finally:
        os.close(fd)


def _sync_directory():
    fd = os.open(LATCH.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _send_stop():
    # Fire-and-forget fallback for an already running legacy server. Never
    # wait for an acknowledgement, a task lock, a normal command or Modbus.
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
            client.setblocking(False)
            client.sendto(b'stop', SERVO)
        return True
    except OSError:
        return False


def engage():
    sent = _send_stop()
    try:
        with _lock(MUTEX, wait=True):
            fd = os.open(LATCH, os.O_WRONLY | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
            try:
                os.utime(fd)
            except BaseException:
                os.close(fd)
                raise
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
        _sync_directory()
    except OSError as error:
        return dict(ok=False, unknown=True, stop_sent=sent,
                    message=f'软急停锁定未确认，立即核对现场并按现场规程隔离动力。{error}')
    return dict(ok=True, stop_sent=sent, message='电机软急停已锁定。各轴卸力未确认，泵阀未主动切换。')


def reset_event():
    # Includes repeated stops on the same inode. Never infer an unlock from an error.
    info = LATCH.lstat()
    if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
        raise RuntimeError('急停锁文件异常')
    identity = f'{info.st_dev}:{info.st_ino}:{info.st_mtime_ns}:{info.st_ctime_ns}'
    return hashlib.sha256(identity.encode()).hexdigest()


def service_stopped(timeout=3):
    state = subprocess.check_output(['systemctl', 'show', UNIT, '-p', 'MainPID', '-p', 'ActiveState'],
                                    text=True, timeout=timeout)
    values = dict(line.split('=', 1) for line in state.splitlines() if '=' in line)
    return values.get('MainPID') == '0' and values.get('ActiveState') in ('inactive', 'failed')


def reset(confirmed, *, expected_event=None, deadline=None):
    if not confirmed or os.geteuid() != 0:
        raise RuntimeError('确认独立承托、危险已排除后，由板端root执行 emergency-reset --confirm-supported')
    with control_lock(exclusive=True), _lock(SERVO+'.lock'):
        if expected_event is not None:
            from coordination.job import read_state
            from coordination.ownership import run_dir
            if read_state(run_dir()).get('active') is not False:
                raise RuntimeError('联合任务未确认退出')
        if not service_stopped():
            raise RuntimeError('电机服务未确认退出，禁止复位')
        with _lock(MUTEX):
            # A newer stop takes precedence over a concurrent reset.
            if not LATCH.is_file() or LATCH.is_symlink() or time.time()-LATCH.lstat().st_mtime < 3:
                raise RuntimeError('锁定不存在、异常或刚收到软急停，请重新核对现场和锁定状态')
            if expected_event is not None:
                if reset_event() != expected_event or deadline is None or time.monotonic_ns() > deadline:
                    raise RuntimeError('急停已变化或复位已过期，保持锁定')
            LATCH.unlink()
        _sync_directory()
    require_clear()
