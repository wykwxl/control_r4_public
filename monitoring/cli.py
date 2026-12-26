#!/usr/bin/env python3
# 功能与用途：启动板端网页监控入口或执行其测试；不自动启停电机和吸盘后台。
"""Linux board entry. This command never starts/stops motor or gas services."""
import argparse
from pathlib import Path
import socket
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'suction/src'))


def main(arguments=None):
    parser = argparse.ArgumentParser(description='R5网页监控与控制台，使用现有板端服务')
    parser.add_argument('command', nargs='?', choices=('serve', 'test', 'service-install'), default='serve')
    parser.add_argument('--host')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--service-mode', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args(arguments)
    if not sys.platform.startswith('linux'):
        raise RuntimeError('请在TQ3588板端运行；本机不运行项目或测试')
    if args.command == 'test':
        import unittest
        suite = unittest.defaultTestLoader.discover(str(ROOT/'monitoring/tests'))
        return 0 if suite.countTestCases() and unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    if not 1 <= args.port <= 65535:
        raise ValueError('端口须在1～65535')
    if args.command == 'service-install':
        from monitoring.install import install
        install(args.host, args.port)
        return 0
    from monitoring.sources import Sampler
    from monitoring.server import Dashboard
    host = args.host or '0.0.0.0'
    if args.service_mode:
        from monitoring.broker import call
        from monitoring.install import load_key
        options = dict(control_key=load_key(), runner=call, persistent_key=True)
    else:
        options = {}
    sampler = Sampler()
    with Dashboard((host, args.port), sampler, **options) as server:
        addresses = [host]
        if host == '0.0.0.0':
            try:
                result = subprocess.run(['hostname', '-I'], capture_output=True, text=True, timeout=2)
                addresses = [v for v in result.stdout.split() if ':' not in v] or ['<驱动板IP>']
            except (OSError, subprocess.TimeoutExpired):
                addresses = ['<驱动板IP>']
        print('R5监控已启动；请在电脑浏览器打开下面的完整地址：', flush=True)
        for address in addresses:
            suffix = '' if args.service_mode else f'#control={server.control_key}'
            print(f'http://{address}:{server.server_port}/{suffix}', flush=True)
        print('输入板端控制密钥后可申请操作。' if args.service_mode else
              '地址中的控制密钥仅本次监控进程有效；不含密钥的地址只可查看。', flush=True)
        print('Ctrl+C仅关闭监控；不停止已建立的联合任务、不撤电机力、不改变泵阀。', flush=True)
        sampler.start()
        try:
            server.serve_forever(poll_interval=.2)
        except KeyboardInterrupt:
            pass
        finally:
            sampler.close()
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        print('R5监控：'+str(error), file=sys.stderr)
        sys.exit(1)
