# 功能与用途：提供局域网监控HTTP服务、页面和接口，校验操作请求并交给独立工作进程。
"""Local-network dashboard. Hardware writes exist only in the bounded worker."""
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
from pathlib import Path
import secrets
import socket
import time
from urllib.parse import parse_qs, urlsplit
import uuid

from controllers.r5 import emergency
from .actions import Actions
from .catalog import display_catalog
from .sources import clean

STICK_PROTOCOL = 'im6014-stick/1'
STICK_SOCKET = '/run/im6014-combined/stick.sock'
STATIC = Path(__file__).resolve().parent/'static'
ASSETS = {'/': ('index.html', 'text/html; charset=utf-8'),
          '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
          '/style.css': ('style.css', 'text/css; charset=utf-8')}


class Dashboard(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, sampler, control_key=None, runner=None, persistent_key=False):
        self.sampler = sampler
        self.boot_id = uuid.uuid4().hex
        self.control_key = control_key or secrets.token_urlsafe(24)
        self.persistent_key = persistent_key
        self.actions = Actions(self.boot_id, sampler.snapshot, **({'runner': runner} if runner else {}))
        super().__init__(address, Handler)

    def server_close(self):
        self.actions.close()
        super().server_close()


class Handler(BaseHTTPRequestHandler):
    server_version = 'R5Monitor/1'

    def log_message(self, *_):
        pass  # No per-refresh disk/journal output.

    def authorized(self):
        supplied = self.headers.get('Authorization', '')
        return hmac.compare_digest(supplied.encode(), ('Bearer '+self.server.control_key).encode())

    def valid_host(self):
        try:
            value = urlsplit('http://'+self.headers.get('Host', ''))
            host = value.hostname
            allowed = host == 'localhost'
            if not allowed:
                allowed = ipaddress.ip_address(host) == ipaddress.ip_address(self.connection.getsockname()[0])
            return allowed and (value.port or 80) == self.server.server_port and not value.username
        except (ValueError, TypeError):
            return False

    def send(self, status, data, content='application/json; charset=utf-8', download=None):
        payload = data if isinstance(data, bytes) else json.dumps(clean(data), ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', content)
        self.send_header('Content-Length', str(len(payload)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
        if download:
            self.send_header('Content-Disposition', 'attachment; filename="'+download+'"')
        self.end_headers()
        try:
            self.wfile.write(payload)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        if not self.valid_host():
            return self.send(403, dict(error='请使用驱动板IP或localhost访问'))
        target = urlsplit(self.path)
        if target.path in ASSETS:
            filename, content = ASSETS[target.path]
            return self.send(200, (STATIC/filename).read_bytes(), content)
        if target.path == '/api/state':
            sample = self.server.sampler.snapshot()
            stop = emergency.status()
            if stop.get('latched') is True and self.authorized() and self.headers.get('X-G20-Reset') == '1':
                stop['reset'] = self.server.actions.reset_offers.issue(sample)
            return self.send(200, dict(boot_id=self.server.boot_id, persistent_key=self.server.persistent_key, stick_stream_revision=1,
                                       catalog=display_catalog(), motor_estop=stop, **sample))
        if target.path == '/api/history':
            try:
                after = int(parse_qs(target.query).get('after', ['0'])[0])
                if after < 0:
                    raise ValueError()
            except ValueError:
                return self.send(400, dict(error='序号无效'))
            return self.send(200, self.server.sampler.trends(after)[:120])
        if target.path == '/api/export':
            return self.send(200, dict(state=self.server.sampler.snapshot(), samples=self.server.sampler.trends()),
                             download='r5_monitor_snapshot.json')
        if target.path.startswith('/api/requests/'):
            if not self.authorized():
                return self.send(403, dict(error='控制回执需要控制密钥'))
            try:
                return self.send(200, self.server.actions.get(target.path.rsplit('/', 1)[-1]))
            except KeyError:
                return self.send(404, dict(error='请求记录不存在'))
        return self.send(404, dict(error='没有这个监控接口'))

    def stick_stream(self, request):
        """One authenticated HTTP upgrade. No command on connect or automatic resume."""
        from coordination import stick
        if (self.request_version != 'HTTP/1.1' or
                self.headers.get('Connection', '').lower() != 'upgrade' or
                self.headers.get('Upgrade') != STICK_PROTOCOL or
                not isinstance(request, dict) or set(request) != {'boot_id','profile','session','run'} or
                request['boot_id'] != self.server.boot_id or request['profile'] not in stick.PROFILES or
                type(request['run']) is not int or not isinstance(request['session'], str)):
            return self.send(409, dict(error='遥控握手或板端版本不匹配'))
        self.close_connection = True
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        upgraded = False
        try:
            with stick.control_session(request['profile'], expected=(request['session'], request['run'])) as session:
                self.protocol_version = 'HTTP/1.1'
                upgraded = True
                self.send_response(101)
                self.send_header('Connection','Upgrade')
                self.send_header('Upgrade',STICK_PROTOCOL)
                self.end_headers()
                try:
                    self.stick_frames(session, stick.LEASE)
                except Exception as error:
                    reason = '采样超时' if isinstance(error, TimeoutError) else str(error)
                    print('STICK_STREAM exit', session.profile, session.phase, 'seq', session.seq,
                          'gate', session.gate, 'last_ms', round((time.monotonic()-session.received)*1000),
                          reason[:200], flush=True)
                    try:
                        self.send_frame(dict(error=reason[:200] or '连续遥控连接中断'))
                    except OSError:
                        pass
        except Exception as error:
            if not upgraded:
                return self.send(409, dict(error=str(error)[:200]))
            print('STICK_STREAM cleanup', str(error)[:200], flush=True)

    def send_frame(self, data):
        self.wfile.write(json.dumps(data,ensure_ascii=False,allow_nan=False).encode()+b'\n')

    def stick_frames(self, session, lease):
        # Bind the next, freshly centered confirmation to this connection and this HOME.
        nonce = secrets.token_hex(16)
        session.received = time.monotonic()
        session.deadline = session.received + lease
        self.send_frame(dict(stream=1, challenge=nonce, profile=session.profile))
        peak = 0
        while not session.closed:
            data = bytearray()
            while True:
                remaining = session.deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError()
                self.connection.settimeout(remaining)
                chunk = self.rfile.read1(1025-len(data))
                if not chunk:
                    raise ConnectionError('G20 已断开')
                data.extend(chunk)
                if len(data)>1024 or b'\n' in data[:-1]:
                    raise ValueError('输入过长或排队')
                if data.endswith(b'\n'):
                    break
            frame = json.loads(data)
            neutral = None
            if session.phase == 'open':
                if not isinstance(frame, dict) or frame.pop('challenge',None) != nonce:
                    raise ValueError('开启确认已过期')
            else:
                neutral = frame.pop('neutral', None) if isinstance(frame, dict) else None
                if type(neutral) is not bool or (neutral and frame.get('direction')!='-'):
                    raise ValueError('缺少有效回中状态')
            start = time.monotonic()
            gap = round((start-session.received)*1000)
            peak = max(peak,gap)
            before = session.phase
            reply = session.handle(frame, neutral=neutral)
            work = round((time.monotonic()-start)*1000)
            if before!=session.phase or session.closed or gap>=300 or work>=150:
                print('STICK_STREAM',session.profile,session.phase,'seq',session.seq,'gate',session.gate,
                      'gap_ms',gap,'peak_ms',peak,'work_ms',work,'closed',session.closed,flush=True)
            self.connection.settimeout(.25)
            self.send_frame(dict(reply,gap_ms=gap,peak_ms=peak,work_ms=work))

    def do_POST(self):
        if not self.valid_host():
            return self.send(403, dict(error='Host不符'))
        origin = self.headers.get('Origin')
        if origin and origin != 'http://'+self.headers.get('Host', ''):
            return self.send(403, dict(error='只允许当前页面发起操作'))
        if not self.authorized():
            return self.send(403, dict(error='控制密钥不符，请输入当前控制密钥'))
        path=urlsplit(self.path).path
        if path not in ('/api/action','/api/stick-live','/api/stick-stream'):
            return self.send(404, dict(error='没有这个操作接口'))
        try:
            if path=='/api/stick-stream' and ('Transfer-Encoding' in self.headers or
                    len(self.headers.get_all('Content-Length', []))!=1):
                return self.send(400, dict(error='遥控握手长度无效'))
            length = int(self.headers.get('Content-Length', '0'))
            if not 1 <= length <= 4096 or self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                raise ValueError('请求须为小于4KiB的JSON')
            self.connection.settimeout(2)
            request = json.loads(self.rfile.read(length))
            if path=='/api/stick-stream':
                return self.stick_stream(request)
            if path=='/api/stick-live':
                # Dedicated foreground coordinator. No worker queue or retries.
                if not isinstance(request,dict) or request.pop('boot_id',None)!=self.server.boot_id:
                    raise ValueError('板端会话已变化')
                data=json.dumps(request).encode()+b'\n'
                if len(data)>1024:
                    raise ValueError('摇杆输入过长')
                with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as link:
                    link.settimeout(.60)
                    try:
                        link.connect(STICK_SOCKET)
                    except OSError:
                        raise ValueError('请先在板端开启对应档位的 motor-stick') from None
                    link.sendall(data)
                    with link.makefile('rb') as stream:
                        result=json.loads(stream.readline(4096))
                return self.send(409 if 'error' in result else 200,result)
            record = self.server.actions.submit(request)
            return self.send(202, record)
        except (ValueError, TypeError, OSError) as error:
            return self.send(409, dict(error=str(error)))

    def do_PUT(self):
        self.send(405, dict(error='不支持此方法'))

    do_DELETE = do_PUT
    do_OPTIONS = do_PUT
