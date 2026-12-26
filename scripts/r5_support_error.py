#!/usr/bin/env python3
# 功能与用途：在维护窗口备份R5配置并仅修改支撑停稳误差阈值，不改变零位、增益或开启电机。
"""Explicit board maintenance: change only R5 support_gate_error_deg, offline."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import stat
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]


def update_file(config, degrees):
    if type(degrees) not in (float, int) or not math.isfinite(degrees) or degrees <= 0:
        raise ValueError('停稳误差须为有限正数，单位度')
    config = Path(config)
    if config.is_symlink():
        raise ValueError('配置为符号链接，未改写；请先核对实际配置路径')
    payload = config.read_bytes()
    matches = list(re.finditer(rb'(?m)^support_gate_error_deg=([^\r\n]*)', payload))
    if len(matches) != 1:
        raise ValueError('support_gate_error_deg须存在且唯一；未改其他参数')
    match = matches[0]
    previous = float(match.group(1))
    if not math.isfinite(previous) or previous <= 0:
        raise ValueError('原停稳误差无效，未改写')
    result = dict(config=str(config), previous_deg=previous, error_deg=float(degrees), changed=False, backup=None)
    if previous == degrees:
        return result
    updated = payload[:match.start(1)]+format(degrees, '.12g').encode('ascii')+payload[match.end(1):]
    mode = stat.S_IMODE(config.stat().st_mode)
    backup = config.with_name(config.name+'.before_support_error_'+str(time.time_ns()))
    with backup.open('xb') as stream:
        stream.write(payload)
    os.chmod(backup, mode)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=config.parent, prefix='.r5-support-error-', suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(updated)
            stream.flush()
            os.fsync(stream.fileno())
        os.chmod(temporary, mode)
        os.replace(temporary, config)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    result.update(changed=True, backup=str(backup))
    return result


def require_idle(service):
    probe = subprocess.run(['systemctl', 'is-active', service.UNIT], capture_output=True, text=True)
    if probe.stdout.strip() not in ('inactive', 'failed', 'unknown'):
        raise RuntimeError('先承托并明确R5 hw service-stop；运行中不改停稳参数')
    service.require_preparation_idle()
    if Path(service.SOCKET).exists():
        raise RuntimeError('电机socket仍存在，控制归属待核对；未改写配置')


def main(arguments=None):
    parser = argparse.ArgumentParser(description='板端离线修改R5停稳误差；备份原文件，仅改一个键，不开启电机')
    parser.add_argument('degrees', type=float, help='例如5，单位度；回零到位参数不变')
    args = parser.parse_args(arguments)
    if not sys.platform.startswith('linux'):
        raise RuntimeError('仅在Linux驱动板的维护窗口使用；不要在本机运行项目')
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from controllers.r5 import service
    from coordination.ownership import control_lock
    with control_lock(exclusive=True):
        require_idle(service)
        result = update_file(service.CONFIG, args.degrees)
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    print('仅修改支撑/分段停稳误差；零位、方向、端口、回零到位、PD和预算保留。下次service-start读取。', flush=True)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError) as error:
        print('R5停稳参数：'+str(error), file=sys.stderr)
        sys.exit(1)
