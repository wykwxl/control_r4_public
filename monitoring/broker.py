# 功能与用途：让开机网页与任务执行使用独立的systemd服务，通过本机套接字交接命令。
import json
import math
import os
import socket
import socketserver
import time

from .actions import run_worker, validate


SOCKET = '/run/im6014-monitor-control.sock'
REQUEST_LIMIT = 8192
REPLY_LIMIT = 262144


def call(request):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(35)
            client.connect(SOCKET)
            client.sendall(json.dumps(request).encode()+b'\n')
            with client.makefile('rb') as stream:
                data = stream.readline(REPLY_LIMIT+1)
            if not data.endswith(b'\n') or len(data) > REPLY_LIMIT:
                raise ValueError('控制服务回包不完整')
            reply = json.loads(data)
            if not isinstance(reply, dict) or type(reply.get('ok')) is not bool:
                raise ValueError('控制服务回包格式不符')
            return reply
    except (ValueError, OSError) as error:
        return dict(ok=False, unknown=True, message='板端控制服务回执未确认，未重发：'+str(error))


class Handler(socketserver.StreamRequestHandler):
    timeout = 3

    def handle(self):
        try:
            data = self.rfile.readline(REQUEST_LIMIT+1)
            if not data.endswith(b'\n') or len(data) > REQUEST_LIMIT:
                raise ValueError('控制请求过长或不完整')
            request = json.loads(data)
            if not isinstance(request, dict) or 'boot_id' in request:
                raise ValueError('控制请求无效')
            received = request.pop('received_at', None)
            if type(received) not in (float, int) or not math.isfinite(received) or not 0 <= time.monotonic()-received <= 2:
                raise ValueError('控制请求已过期')
            clean = validate(dict(request, boot_id='local'))
            clean.pop('boot_id')
        except (OSError, ValueError, TypeError) as error:
            result = dict(ok=False, dispatched=False, message=str(error))
        else:
            try:
                result = run_worker(dict(clean, received_at=received))
            except Exception as error:
                result = dict(ok=False, unknown=True, message='控制操作回执未确认，未重发：'+str(error))
        try:
            self.wfile.write(json.dumps(result, ensure_ascii=False).encode()+b'\n')
        except (BrokenPipeError, ConnectionResetError):
            pass


class Server(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True

    def __init__(self, inherited):
        super().__init__(SOCKET, Handler, bind_and_activate=False)
        self.socket.close()
        self.socket = inherited


def main():
    if os.environ.get('LISTEN_PID') != str(os.getpid()) or os.environ.get('LISTEN_FDS') != '1':
        raise RuntimeError('控制服务须由 im6014-monitor-control.socket 启动')
    inherited = socket.socket(fileno=3)
    with Server(inherited) as server:
        server.serve_forever(poll_interval=.2)


if __name__ == '__main__':
    main()
