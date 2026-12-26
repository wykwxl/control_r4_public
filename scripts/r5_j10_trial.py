#!/usr/bin/env python3
# 功能与用途：板端停止维护时选择J10单足对照条件，校验候选配置并保存回退证据。
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from coordination.ownership import control_lock
from controllers.r5.config_path import hardware_config

CONFIG = hardware_config(ROOT)
KEY = re.compile(rb'(?m)^[ \t]*r5_1_j10_trial[ \t]*=[ \t]*([^\r\n]*)(?:\r?\n|$)')
MODES = ('off', 'kp30', 'bias75')


def sha(payload):
    return hashlib.sha256(payload).hexdigest()


def require_idle():
    output = subprocess.check_output(
        ['systemctl', 'show', 'im6014-r5-servo.service', '-p', 'MainPID', '-p', 'ActiveState'], text=True)
    state = dict(line.split('=', 1) for line in output.splitlines() if '=' in line)
    if state.get('MainPID') != '0' or state.get('ActiveState') not in ('inactive', 'failed'):
        raise RuntimeError('R5后台仍在运行，请在承托维护窗口先停止服务')


def trial_candidate(before, selected):
    matches = KEY.findall(before)
    if len(matches) > 1:
        raise RuntimeError('存在重复的J10试验配置')
    current = matches[0].strip().decode() if matches else 'off'
    if current not in MODES:
        raise RuntimeError('现有J10试验配置无效')
    if current == selected:
        return current, before
    baseline = KEY.sub(b'', before)
    if selected == 'off':
        return current, baseline
    newline = b'\r\n' if b'\r\n' in baseline else b'\n'
    return current, b'r5_1_j10_trial='+selected.encode()+newline+baseline


def main():
    parser = argparse.ArgumentParser(description='选择单足分段的J10增益或补偿对照。仅在维护时写配置。')
    parser.add_argument('trial', choices=MODES)
    args = parser.parse_args()
    if os.geteuid() != 0:
        raise RuntimeError('请在板端使用root终端')
    with control_lock(exclusive=True), os.fdopen(
            os.open('/run/im6014-R5.sock.lock', os.O_CREAT | os.O_WRONLY | os.O_NOFOLLOW, 0o600), 'wb') as motor:
        fcntl.flock(motor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        require_idle()
        if CONFIG.is_symlink():
            raise RuntimeError('R5配置是符号链接')
        before = CONFIG.read_bytes()
        current, candidate = trial_candidate(before, args.trial)
        snapshot = None
        with tempfile.NamedTemporaryFile(prefix='.j10-trial-', dir=CONFIG.parent, delete=False) as stream:
            path = Path(stream.name)
            stream.write(candidate)
        try:
            result = subprocess.run(
                [str(ROOT/'build/R5/r5ctl'), 'validate', '--config', str(path), '--gait', 'R5_2-1'],
                cwd=ROOT, capture_output=True, text=True, check=True)
            if args.trial != 'off' and 'R5_1分段J10试验='+args.trial not in result.stdout:
                raise RuntimeError('板端导出信息缺少所选J10试验档，请先更新并构建R5')
            if candidate != before:
                os.chmod(path, stat.S_IMODE(CONFIG.stat().st_mode))
                require_idle()
                if CONFIG.is_symlink() or CONFIG.read_bytes() != before:
                    raise RuntimeError('配置在校验期间发生变化')
                history = CONFIG.parent/'parameter_history'
                history.mkdir(exist_ok=True)
                snapshot = Path(tempfile.mkdtemp(prefix='J10_TRIAL_', dir=history))
                (snapshot/'hardware.before.conf').write_bytes(before)
                (snapshot/'hardware.after.conf').write_bytes(candidate)
                record = dict(previous_trial=current, selected_trial=args.trial, axis='J10',
                              scope='R5_1_staged_forward', before_sha256=sha(before), after_sha256=sha(candidate),
                              effective_j10_swing_kp=30 if args.trial=='kp30' else 25,
                              competing_swing_bias_fraction=.75 if args.trial=='bias75' else 1.,
                              board_runtime_verified=False)
                (snapshot/'receipt.json').write_text(json.dumps(record, indent=2)+'\n', encoding='utf-8')
                os.replace(path, CONFIG)
                if CONFIG.read_bytes() != candidate:
                    raise RuntimeError('写入后配置校验失败，备份在 '+str(snapshot))
        finally:
            path.unlink(missing_ok=True)
        print(f'J10试验档 {args.trial}，配置SHA-256 {sha(candidate)}')
        if snapshot:
            print(f'完整前后配置和试验回执保存在 {snapshot}')
        print('配置验证通过，电机后台保持停止')


if __name__ == '__main__':
    try:
        main()
    except subprocess.CalledProcessError as error:
        raise SystemExit(error.stderr or error.stdout or str(error)) from error
    except (OSError, RuntimeError) as error:
        raise SystemExit('J10试验档选择失败：'+str(error)) from error
