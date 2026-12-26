#!/usr/bin/env python3
# 功能与用途：在R5服务停止时管理临时调度优先级试验配置，用于排查周期超时；不自动启停服务。
"""Explicit, stopped-service setup for the R5 stationary scheduler comparison.

No build, start, stop, motor socket command, port access or global scheduler edit.
Only our marked drop-in under /run/systemd/system is written/removed.
"""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import shlex
import stat
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BINARY = ROOT / 'build/R5/r5ctl'
UNIT = 'im6014-r5-servo.service'
ENV_KEY = 'IM6014_SCHEDULER_TRIAL_PRIORITY'
RUNTIME_ROOT = Path('/run/systemd/system')
DROP_IN = RUNTIME_ROOT / (UNIT + '.d') / '90-control-r4-scheduler-trial.conf'
NATIVE_LOCK = Path('/run/im6014-R5.sock.lock')
HEADER = '# control_r4 stationary scheduler trial revision 1\n'


def run(arguments):
    return subprocess.run(arguments, check=True, capture_output=True, text=True,
                          env=dict(os.environ, LC_ALL='C')).stdout


def unit_info():
    properties = ('LoadState', 'ActiveState', 'SubState', 'MainPID',
                  'WorkingDirectory', 'ExecStart', 'Environment')
    arguments = ['systemctl', 'show', UNIT, '--no-pager']
    for key in properties:
        arguments.extend(('-p', key))
    return dict(line.split('=', 1) for line in run(arguments).splitlines() if '=' in line)


def environment(info):
    return dict(item.split('=', 1) for item in shlex.split(info.get('Environment', '')) if '=' in item)


def require_target_stopped(info):
    if info.get('LoadState') != 'loaded':
        raise RuntimeError('R5服务未加载；本工具不安装服务')
    if info.get('ActiveState') not in ('inactive', 'failed') or info.get('MainPID') != '0':
        raise RuntimeError('R5服务仍在运行/切换；先可靠承托、脱附并明确R5 hw service-stop')
    if Path(info.get('WorkingDirectory', '')).resolve() != ROOT:
        raise RuntimeError('R5服务工作目录不是本项目，未修改')
    command = info.get('ExecStart', '')
    match = re.search(r'\bpath=([^;]+);', command)
    if not match or Path(match.group(1).strip()).resolve() != BINARY:
        raise RuntimeError('R5服务程序路径不是本项目r5ctl，未修改')
    if not re.search(r'--socket\s+/run/im6014-R5\.sock(?:\s|;)', command):
        raise RuntimeError('R5服务socket不是既定独立socket，未修改')


@contextmanager
def mutation_lock():
    # Same control lock as service-start; also reject an independently running
    # native R5 backend even when systemd itself reports inactive.
    import fcntl
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from coordination.ownership import control_lock
    with control_lock(exclusive=True):
        fd = os.open(NATIVE_LOCK, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        try:
            details = os.fstat(fd)
            if not stat.S_ISREG(details.st_mode) or details.st_uid != os.geteuid():
                raise RuntimeError('电机后台锁文件所有者/类型异常')
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError('仍有原生R5后台持锁，未修改') from error
            yield
        finally:
            os.close(fd)


def owned_text():
    if DROP_IN.is_symlink():
        raise RuntimeError('试验文件是符号链接，拒绝覆盖或删除')
    if not DROP_IN.exists():
        return None
    text = DROP_IN.read_text(encoding='utf-8')
    pattern = re.escape(HEADER) + r'\[Service\]\nEnvironment=' + ENV_KEY + r'=([0-9]{1,2})\n'
    match = re.fullmatch(pattern, text)
    if not match or not 1 <= int(match.group(1)) <= 20:
        raise RuntimeError('同名文件不是本工具管理的有效试验配置，未覆盖/删除')
    return text


def checked_parent():
    if RUNTIME_ROOT.is_symlink() or DROP_IN.parent.is_symlink():
        raise RuntimeError('运行时配置目录是符号链接，未修改')
    if not DROP_IN.parent.resolve().is_relative_to(RUNTIME_ROOT.resolve()):
        raise RuntimeError('试验配置越出运行时unit目录，未修改')
    return DROP_IN.parent


def write_text(text):
    parent = checked_parent()
    owned_text()  # Never replace an unrelated file, including during rollback.
    parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=parent,
                                         prefix='.scheduler-trial-', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(text)
        temporary.chmod(0o644)
        temporary.replace(DROP_IN)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def remove_owned():
    checked_parent()
    if owned_text() is not None:
        DROP_IN.unlink()


def reload_units():
    run(['systemctl', 'daemon-reload'])


def rollback(old):
    if old is None:
        remove_owned()
    else:
        write_text(old)
    reload_units()


def enable(priority=10):
    if not 1 <= priority <= 20:
        raise RuntimeError('试验优先级必须为1..20；建议先用10')
    with mutation_lock():
        info = unit_info()
        require_target_stopped(info)
        old = owned_text()
        prior_value = environment(info).get(ENV_KEY)
        if old is None and prior_value is not None:
            raise RuntimeError('已有其他配置设置同名环境变量，未覆盖')
        if old is not None and prior_value != old.split(ENV_KEY + '=', 1)[1].strip():
            raise RuntimeError('现有试验文件与有效环境不一致，未修改')
        caps = json.loads(run([str(BINARY), 'capabilities']))
        if caps.get('model_family') != 'R5' or caps.get('scheduler_trial_revision') != 1:
            raise RuntimeError('r5ctl未加载调度对照版本；先在服务停止时构建')
        text = HEADER + '[Service]\nEnvironment=' + ENV_KEY + '=' + str(priority) + '\n'
        write_text(text)
        try:
            reload_units()
            updated = unit_info()
            require_target_stopped(updated)
            if environment(updated).get(ENV_KEY) != str(priority):
                raise RuntimeError('调度试验环境读回不符')
        except Exception as error:
            try:
                rollback(old)
            except Exception as recovery:
                raise RuntimeError(str(error) + '; 配置回退失败: ' + str(recovery)) from error
            raise


def disable():
    with mutation_lock():
        info = unit_info()
        require_target_stopped(info)
        old = owned_text()
        if old is not None:
            remove_owned()
            try:
                reload_units()
            except Exception as error:
                try:
                    rollback(old)
                except Exception as recovery:
                    raise RuntimeError(str(error) + '; 配置回退失败: ' + str(recovery)) from error
                raise
        if environment(unit_info()).get(ENV_KEY) not in (None, '', '0'):
            raise RuntimeError('本工具配置已移除，但其他配置仍设置试验变量；未修改其他文件，不要启动测试')


def status():
    info = unit_info()
    pid = int(info.get('MainPID', '0'))
    result = dict(unit=UNIT, active_state=info.get('ActiveState'), main_pid=pid,
                  configured_priority=environment(info).get(ENV_KEY, '0'),
                  runtime_file=str(DROP_IN), runtime_file_present=DROP_IN.exists())
    if pid:
        try:
            policy = os.sched_getscheduler(pid)
            result.update(observed_policy={os.SCHED_OTHER:'SCHED_OTHER', os.SCHED_RR:'SCHED_RR',
                                           os.SCHED_FIFO:'SCHED_FIFO'}.get(policy, str(policy)),
                          observed_priority=os.sched_getparam(pid).sched_priority)
        except OSError as error:
            result['process_query_error'] = str(error)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('status', 'enable', 'disable'), nargs='?', default='status')
    parser.add_argument('--priority', type=int, default=10)
    args = parser.parse_args()
    if not sys.platform.startswith('linux'):
        raise RuntimeError('仅在Linux驱动板运行；本机不运行项目')
    if args.action != 'status':
        if os.geteuid() != 0:
            raise RuntimeError('修改运行时试验配置需要板端root')
        if args.action == 'enable':
            enable(args.priority)
        else:
            disable()
        print('运行时试验配置已处理；未启动或停止服务。')
    print(json.dumps(status(), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        print('调度对照：' + str(error), file=sys.stderr)
        sys.exit(1)
