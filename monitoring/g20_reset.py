"""Paired G20 only. No motor, gas or service start operations in this module."""
import base64
import hashlib
import os
from pathlib import Path
import re
import secrets
import stat
import subprocess
import tempfile
import threading
import time

from controllers.r5 import emergency

PIN = Path('/var/lib/im6014-g20-reset.sha256')
HEX = re.compile('[0-9a-f]{64}')
SECOND = 1_000_000_000
FIELDS = {'event', 'begin', 'ticket', 'issued', 'public_key', 'proof', 'confirmed'}


def paired():
    info = PIN.lstat()
    if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022 or info.st_size > 65:
        raise ValueError('G20 授权文件权限异常')
    value = PIN.read_text(encoding='ascii').strip()
    if not HEX.fullmatch(value):
        raise ValueError('G20 授权指纹格式错误')
    return value


def validate(request):
    if (request['confirmed'] is not True or
            not all(isinstance(request[k], str) and HEX.fullmatch(request[k]) for k in ('event', 'begin', 'ticket')) or
            not isinstance(request['issued'], str) or not re.fullmatch('[0-9]{1,20}', request['issued'])):
        raise ValueError('复位确认或时限字段错误')
    for field, size in [('public_key', 294), ('proof', 256)]:
        if not isinstance(request[field], str) or len(base64.b64decode(request[field], validate=True)) != size:
            raise ValueError('G20 复位签名格式错误')


class Offers:
    """Short-lived, process-local tickets. No locks shared with priority STOP."""
    def __init__(self):
        self.tickets = {}
        self.lock = threading.Lock()
        self.probe = threading.Lock()
        self.checked = 0
        self.stopped = False

    def issue(self, sample):
        if sample.get('task_read_error') or (sample.get('task') or {}).get('active') is not False:
            return dict(reason='联合任务未确认退出')
        try:
            pin = paired()
            event = emergency.reset_event()
            with self.probe:
                if not self.checked or time.monotonic() - self.checked >= 1:
                    self.stopped = emergency.service_stopped(timeout=.6)
                    self.checked = time.monotonic()
                if not self.stopped:
                    return dict(reason='电机服务未退出，请核实现场及停服状态')
            with self.lock:
                issued = time.monotonic_ns()
                ticket = secrets.token_hex(32)
                while len(self.tickets) >= 128:
                    self.tickets.pop(next(iter(self.tickets)))
                self.tickets[ticket] = (event, issued)
                return dict(event=event, ticket=ticket, issued=str(issued), fingerprint=pin)
        except FileNotFoundError:
            return dict(reason='尚未登记 G20 指纹或急停状态已变化')
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
            return dict(reason='无法确认配对、急停或电机服务状态')

    def consume(self, request):
        event = request['event']
        with self.lock:
            first = self.tickets.pop(request['begin'], None)
            last = self.tickets.pop(request['ticket'], None)
        now = time.monotonic_ns()
        if (not first or first[0] != event or last != (event, int(request['issued'])) or
                not 3*SECOND <= now-first[1] <= 30*SECOND or not 0 <= now-last[1] <= 2*SECOND):
            raise ValueError('复位凭据已变化或超时，请重新核实')


def message(request):
    return ('im6014-g20-reset-v1\n' + '\n'.join(request[k] for k in
            ('event', 'begin', 'ticket', 'issued', 'request_id'))).encode('ascii')


def execute(request):
    validate(request)
    public = base64.b64decode(request['public_key'], validate=True)
    if not secrets.compare_digest(hashlib.sha256(public).hexdigest(), paired()):
        raise ValueError('未授权的 G20')
    deadline = int(request['issued']) + 2*SECOND
    if not 0 <= deadline-time.monotonic_ns() <= 2*SECOND:
        raise ValueError('复位已过期')
    with tempfile.TemporaryDirectory(prefix='g20-verify-') as folder:
        key = Path(folder)/'public.der'
        proof = Path(folder)/'proof'
        key.write_bytes(public)
        proof.write_bytes(base64.b64decode(request['proof'], validate=True))
        result = subprocess.run(['/usr/bin/openssl', 'dgst', '-sha256', '-keyform', 'DER',
                                 '-verify', str(key), '-signature', str(proof)],
                                input=message(request), capture_output=True, timeout=1)
        if result.returncode:
            raise ValueError('G20 复位签名无效')
    try:
        emergency.reset(True, expected_event=request['event'], deadline=deadline)
    except Exception as error:
        return dict(ok=False, unknown=True, message='复位未确认，请核对板端状态。'+str(error))
    return dict(ok=True, message='软急停已解除，未使能、未回零、未恢复任务。')


if __name__ == '__main__':
    # Local enrolment only. Never overwrite the existing device from a remote request.
    import sys
    if os.geteuid() != 0 or len(sys.argv) != 2 or sys.argv[1] != 'pair':
        sys.exit('请在板端以 root 执行 python3 -m monitoring.g20_reset pair')
    fingerprint = input('核对并输入 G20 显示的 64 位复位指纹：').strip().lower()
    if not HEX.fullmatch(fingerprint) or not os.access('/usr/bin/openssl', os.X_OK):
        sys.exit('指纹错误或缺少 /usr/bin/openssl，未登记')
    if PIN.exists():
        if paired() != fingerprint:
            sys.exit('已登记其他设备，拒绝覆盖')
        print('已登记这台 G20')
        sys.exit(0)
    with os.fdopen(os.open(PIN, os.O_CREAT | os.O_EXCL | os.O_WRONLY | os.O_NOFOLLOW, 0o600), 'w') as file:
        file.write(fingerprint+'\n')
    print('已登记 G20 复位指纹', paired())
