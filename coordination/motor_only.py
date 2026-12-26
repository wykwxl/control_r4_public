"""One finite, explicitly supported R5 action. Does not write to the gas controller."""
import argparse
import json
import subprocess
import sys
import time
import uuid
from pathlib import Path

from controllers.r5 import emergency, service as motor
from scripts import r5_turn30
from suction_app.protocol import SensorError
from suction_app.stage_control import load_policy
from . import free_plan, job
from .ownership import control_lock, run_dir
from .sequence import require, finite, motor_health


def reference(profile, keys, cycles=1, *, prepare=False):
    require(type(cycles) is int and cycles in (1, 2, 4) and
            (cycles == 1 or keys.endswith(('w', 's'))), '前后仅支持 1、2、4 周期，转向仅一次')
    if prepare:
        motor.require_preparation_idle()
    if profile == 'pair-v2':
        require(keys in ('w', 's', 'a', 'd'), '双足仅支持单条 w/s/a/d')
        action = free_plan.DIRECTIONS[keys]
        if keys in ('a', 'd'):
            path = r5_turn30.reference(action)
            check = 'turn30-v2-check-' + action
        else:
            path = motor.adapter('R5_2-1').prepared(action, cycles, generate=prepare)
            check = 'motor-check-' + action
        extra = ['--motor-cycles', str(cycles)] if cycles > 1 else []
        result = subprocess.run([str(motor.BINARY), check, '--config', str(motor.CONFIG),
                                 '--gait', 'R5_2-1', '--trajectory', str(path), *extra],
                                capture_output=True, text=True, timeout=5)
        require(result.returncode == 0, '双足轨迹核对失败 '+result.stderr.strip())
        return action, '-' if cycles == 1 else str(cycles), str(path)
    require(profile in free_plan.planner.V3_KEYS and keys in free_plan.planner.V3_KEYS[profile],
            '单足 V3 档位、方向或首腿未开放')
    request = free_plan.parse_keys(keys, profile, motor_cycles=cycles)
    if prepare:
        free_plan.prepare(request)
    plan = free_plan.load_plan(request)
    action = 'v3' if cycles == 1 else 'v3-' + keys[-1]
    return action, ''.join(map(str, plan.round_starts)), str(plan.path)


def cycle_references(prepare):
    profiles = {**free_plan.planner.V3_KEYS, 'pair-v2': ('w', 's')}
    count = 0
    for profile, keys in profiles.items():
        for key in keys:
            if key[-1] in 'ws':
                for cycles in (2, 4):
                    print(profile, key, cycles, '周期', flush=True)
                    reference(profile, key, cycles, prepare=prepare)
                    count += 1
    print(count, '组多周期参考核验通过，未启动服务或发送动作')


def verify_outputs(gas, now, limit):
    stamp = gas.get('stage', {}).get('monotonic_s')
    age = gas.get('relay_age_s')
    coils = gas.get('coils')
    require(finite(age) and finite(stamp) and age >= 0 and stamp <= now and
            age + now - stamp <= limit and not gas.get('relay_error') and
            isinstance(coils, list) and len(coils) == 8 and all(bit is False for bit in coils),
            '泵阀未全部 OFF 或继电器读回陈旧')
    for name in ('stage', 'biped_stage'):
        gate = gas.get(name, {})
        require(gate.get('active') is False and not gate.get('fault'), '有气路分段许可或故障')


def check_outputs(isolated):
    from suction_app import manual as gas
    if isolated:
        # Stopping the daemon alone does not turn outputs off. The operator
        # must separately confirm physical isolation and detached feet.
        result = subprocess.run(['systemctl', 'show', gas.UNIT, '-p', 'ActiveState', '-p', 'MainPID'],
                                text=True, capture_output=True, timeout=2, check=True)
        info = dict(row.split('=', 1) for row in result.stdout.splitlines() if '=' in row)
        require(info.get('ActiveState') == 'inactive' and info.get('MainPID') == '0' and
                not Path(gas.SOCKET).exists(), '隔离模式要求吸盘服务已停且气路硬件已物理隔离')
        return
    policy = load_policy()
    reply = gas.exchange(dict(action='status', request_id=uuid.uuid4().hex), timeout=.6)
    verify_outputs(reply['status'], time.monotonic(), policy['relay_max_age_seconds'])


def ready(current, session, run, profile):
    motor.require_family(current)
    motor.require_fault_policy(current)
    motor_health(current)
    require(current.get('motor_once_revision') == 1 and current.get('stage_session') == session and
            current.get('stage_run') == run and current.get('state') == 'WAIT' and
            current.get('stage_active') is False and current.get('ready') is True and
            current.get('home_verified') is True and not any(current.get('released_joints', [])), '独立步态要求本次会话已回零 WAIT、16轴正常且无其他动作')
    if profile == 'pair-v2':
        require(current.get('turn30_revision') == 2 and current.get('turn30_p002_match') is True,
                '双足 V2 需要匹配 P002')
    else:
        require(current.get('free_v3_revision') == 1 and current.get('free_v3_config_ready') is True,
                'V3 参数或执行器版本不匹配')


def start(args, expected_job, received_at):
    emergency.require_clear()
    cycles = args.get('cycles', 1)
    action, starts, path = reference(args['profile'], args['keys'], cycles)
    motor.ensure_other_stopped()
    with control_lock(exclusive=True):
        task = job.read_state(run_dir())
        require(task.get('active') is False and task.get('job') == expected_job, '联合任务活动或已变化')
        session, run = args['session'], args['run']
        current = motor.status()
        ready(current, session, run, args['profile'])
        require(cycles == 1 or current.get('motor_cycles_revision') == 1,
                '运行中的电机服务未支持多周期，请核对板端版本')
        check_outputs(args['isolated'])
        emergency.require_clear()
        require(0 <= time.monotonic()-received_at <= 2, '本次方向请求已过期，未发送')
        # Already under the exclusive control lock. call() would re-lock shared.
        try:
            reply = motor._call(f'motor-once {session} {run} {action} {starts} {path}')
        except (OSError, UnicodeError) as exc:
            return dict(ok=False, unknown=True, message='电机回执未知，禁止重发，请核对当前状态 '+str(exc))
    scope = f'{cycles} 周期' if args['keys'][-1] in 'ws' else '转向一次'
    return dict(ok=True, message=f"{args['profile']} {args['keys']} {scope} 已受理，停稳后自动推进，结束保持",
                output=reply)


def main():
    parser = argparse.ArgumentParser(description='独立电机单次动作，完成后保持，不控制泵阀')
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('status')
    sub.add_parser('hold')
    sub.add_parser('prepare-cycles', help='停机准备并核验全部 2、4 周期平移参考')
    sub.add_parser('check-cycles', help='只读核验全部 2、4 周期平移参考')
    for name in ('prepare', 'check', 'start'):
        p = sub.add_parser(name, allow_abbrev=False)
        p.add_argument('profile', choices=(*free_plan.planner.V3_KEYS, 'pair-v2'))
        p.add_argument('keys', type=str.lower)
        p.add_argument('--cycles', type=int, choices=(1, 2, 4), default=1)
        if name == 'start':
            p.add_argument('--supported-test', action='store_true', required=True,
                           help='确认独立承托、脚端脱附、泵阀 OFF 和净空')
            p.add_argument('--isolated', action='store_true', help='确认吸盘硬件已物理隔离且服务已停')
    opts = parser.parse_args()
    if opts.command in ('prepare-cycles', 'check-cycles'):
        return cycle_references(opts.command == 'prepare-cycles')
    if opts.command in ('prepare', 'check'):
        print('参考核对通过，未启动服务或发送动作',
              *reference(opts.profile, opts.keys, opts.cycles, prepare=opts.command == 'prepare'))
        return
    current = motor.status()
    motor.require_family(current)
    if opts.command == 'status':
        print(json.dumps(current, ensure_ascii=False))
        return
    session, run = current['stage_session'], current['stage_run']
    if opts.command == 'hold':
        require(current.get('stage_profile') == 'r5_motor_once' and current.get('stage_active'),
                '没有可取消的独立单次动作')
        print(motor.call(f'motor-once-hold {session} {run}'))
        return
    result = start(dict(profile=opts.profile, keys=opts.keys, cycles=opts.cycles, isolated=opts.isolated,
                        session=session, run=run), job.status().get('job'), time.monotonic())
    print(result['message'])
    if not result['ok']:
        sys.exit(1)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, SensorError, subprocess.SubprocessError) as error:
        sys.exit('独立电机操作失败，请核对状态，勿自动重发。'+str(error))
