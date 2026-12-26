"""Opt-in Linux MuJoCo console. No device IPC, live actions or cache writes."""
import argparse
import json
import math
from pathlib import Path
import secrets
import subprocess
import threading
import time
from http.server import ThreadingHTTPServer
from urllib.parse import urlsplit

from .catalog import display_catalog
from .server import Handler

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / 'build/R5_free/r5_stick_model'
PROFILES = ('v4-30-standard','v4-30-optimized','v4-15-standard','v4-15-optimized','pair-v3')
LEASE = .65
NEUTRAL = '-'


class Intent:
    """One owner, no queue. Every landing requires a new post-landing observation."""
    def __init__(self, profile, now):
        if profile not in PROFILES:
            raise ValueError('未知模型档位')
        self.profile = profile
        self.owner = secrets.token_hex(16)
        self.deadline = now + LEASE
        self.sequence = 0
        self.boundary = 0
        self.phase = 'initializing'
        self.current = self.direction = self.previous = NEUTRAL
        self.neutral_seen = False
        self.leg = self.message = ''
        self.metrics = {}

    def receive(self, owner, seq, direction, seen, now):
        if now >= self.deadline or not secrets.compare_digest(self.owner, owner):
            raise ValueError('模拟会话已过期或归属不符')
        if type(seq) is not int or seq != self.sequence + 1 or type(seen) is not int or not 0 <= seen <= self.boundary:
            raise ValueError('模拟输入序号或边界不匹配')
        if direction not in ('w', 's', 'a', 'd', NEUTRAL):
            raise ValueError('方向无效')
        self.sequence, self.deadline = seq, now + LEASE
        self.direction = direction
        if self.phase in ('swing', 'initializing', 'fault') or seen != self.boundary:
            return None
        if direction == NEUTRAL:
            self.neutral_seen = True
            self.message = ''
            return None
        if not self.neutral_seen:
            self.message = '首次就绪后请回中'
            return None
        # V4 selects the transfer leg on the simulator's settled boundary.
        # The independent V3 export path retains its own reversal restriction.
        self.phase, self.current, self.message = 'swing', direction, ''
        self.leg = ''
        return direction

    def settled(self, metrics):
        if self.phase == 'swing':
            self.previous = self.current
            self.boundary += 1
        elif self.phase != 'initializing':
            raise ValueError('重复落脚事件')
        self.current = NEUTRAL
        self.phase = 'hold'
        self.metrics = metrics

    def status(self):
        return dict(model_only=True, seq=self.sequence, boundary=self.boundary, phase=self.phase,
                    current=self.current, direction=self.direction, leg=self.leg,
                    message=self.message, metrics=self.metrics, centered=self.neutral_seen)


class ModelConsole:
    def __init__(self):
        self.lock = threading.Lock()
        self.session = self.process = None

    def _close(self):
        process = self.process
        self.session = self.process = None
        if process:
            if process.poll() is None:
                process.kill()
            process.wait(timeout=2)
            process.stdin.close()

    def close(self):
        with self.lock:
            self._close()

    def expire(self):
        with self.lock:
            if self.session and self.session.deadline <= time.monotonic():
                print('MODEL expired', self.session.profile, self.session.phase,
                      self.session.boundary, self.session.sequence, flush=True)
                self._close()

    def handle(self, request):
        with self.lock:
            now = time.monotonic()
            session = self.session
            if session and now >= session.deadline:
                self._close()
                session = None
            if set(request) == {'profile', 'confirm_model_only'} and request['confirm_model_only'] is True:
                if session:
                    raise ValueError('模型正由其他会话使用')
                session = Intent(request['profile'], now)
                process = subprocess.Popen([str(MODEL), session.profile], cwd=ROOT,
                                           stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                           text=True, encoding='utf-8', bufsize=1)
                self.session, self.process = session, process
                threading.Thread(target=self._read, args=(session, process), daemon=True).start()
                return dict(session.status(), owner=session.owner)
            if not session or not isinstance(request.get('owner'), str):
                raise ValueError('请重新开启模拟')
            if set(request) == {'owner', 'close'} and request['close'] is True:
                if not secrets.compare_digest(request['owner'], session.owner):
                    raise ValueError('归属不符')
                self._close()
                return dict(model_only=True, closed=True)
            if set(request) != {'owner', 'seq', 'direction', 'boundary'}:
                raise ValueError('输入字段无效')
            command = session.receive(request['owner'], request['seq'], request['direction'],
                                      request['boundary'], now)
            if command:
                self.process.stdin.write(command+'\n')
                self.process.stdin.flush()
            return session.status()

    def _read(self, session, process):
        # The native program blocks on stdin after *each* settled boundary.
        # No reader thread, timer, stale sample or old model can start a step.
        try:
            tick = 0
            with process.stdout:
                for line in process.stdout:
                    if not line.startswith('@'):
                        continue
                    fields = line.split()
                    if fields[0] == '@fault':
                        raise RuntimeError(line[7:].strip())
                    if fields[0] == '@swing':
                        started = time.monotonic()
                        with self.lock:
                            if session is not self.session:
                                return
                            session.leg = fields[1]
                        continue
                    if fields[0] == '@ready':
                        metrics = {}
                        tick = int(fields[1])
                    elif fields[0] == '@landed':
                        if int(fields[1]) != session.boundary+1:
                            raise ValueError('模型步数不符')
                        delta = (int(fields[2])-tick)/1000
                        tick = int(fields[2])
                        angles = [math.degrees(float(v)) for v in fields[9].split(',')]
                        metrics = dict(zip(('x','y','yaw','torque','start','end'), map(float, fields[3:9])))
                        metrics.update(pair_low_ms=int(fields[10]), j5_peak_deg=float(fields[11]))
                        if len(angles) != 16 or not all(map(math.isfinite, angles+list(metrics.values()))):
                            raise ValueError('非有限模型状态')
                        metrics.update(seconds=delta, q_deg=angles)
                        # Do not complete the virtual swing faster than simulated time.
                        remaining = delta-(time.monotonic()-started)
                        if remaining > 0:
                            time.sleep(remaining)
                    else:
                        raise ValueError('未知模型事件')
                    with self.lock:
                        if session is not self.session:
                            return
                        session.settled(metrics)
                        print('MODEL', session.boundary, session.previous, session.leg, metrics, flush=True)
            raise RuntimeError('模型已退出')
        except Exception as error:
            with self.lock:
                if session is self.session:
                    session.phase = 'fault'
                    session.message = str(error)[:240]
                    session.current = NEUTRAL


class ModelHandler(Handler):
    # Do not inherit any live route, sampler, action broker or motor/valve status.
    def do_GET(self):
        if not self.valid_host():
            return self.send(403, dict(error='主机不符'))
        path = urlsplit(self.path).path
        if path == '/api/history':
            return self.send(200, [])
        if path != '/api/state':
            return self.send(404, dict(error='仅限模型'))
        return self.send(200, dict(boot_id=self.server.boot_id, stick_model=1, stick_revision=3,
                                   stick_profiles=PROFILES, collector_age_s=0,
                                   catalog=display_catalog(), task=dict(active=False, phase='IDLE'),
                                   motor=dict(live=False, joints=[]), gas=dict(live=False),
                                   motor_estop=dict(latched=None), sequence=time.monotonic_ns()//1000000))

    def do_POST(self):
        if not self.valid_host() or self.headers.get('Origin') or not self.authorized():
            return self.send(403, dict(error='请核对模型地址和临时密钥'))
        if self.path != '/api/stick-model':
            return self.send(404, dict(error='模拟端口拒绝一切实机请求'))
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 512 or self.headers.get_content_type() != 'application/json':
                raise ValueError('无效输入')
            self.connection.settimeout(.5)
            request = json.loads(self.rfile.read(size))
            if not isinstance(request, dict) or request.pop('boot_id', None) != self.server.boot_id:
                raise ValueError('模型已更换')
            return self.send(200, self.server.model.handle(request))
        except (OSError, ValueError, TypeError, subprocess.SubprocessError) as error:
            return self.send(409, dict(error=str(error)))


class ModelServer(ThreadingHTTPServer):
    def service_actions(self):
        self.model.expire()


def main():
    parser = argparse.ArgumentParser(description='G20 纯仿真，默认仅监听本机')
    parser.add_argument('--host', default='127.0.0.1')
    args = parser.parse_args()
    if not MODEL.is_file():
        raise RuntimeError('请先构建 r5_stick_model')
    if subprocess.check_output([str(MODEL),'--model-revision'],text=True,timeout=5).strip()!='stick-03 v4 pair-v3':
        raise RuntimeError('模型版本不匹配，请重新编译')
    with ModelServer((args.host, 8766), ModelHandler) as server:
        server.model = ModelConsole()
        server.boot_id = secrets.token_hex(16)
        server.control_key = secrets.token_hex(12)
        print('仅仿真，不能控制或急停实机。端口 8766，本次临时密钥', server.control_key, flush=True)
        try:
            server.serve_forever(.1)
        except KeyboardInterrupt:
            pass
        finally:
            server.model.close()


if __name__ == '__main__':
    main()
