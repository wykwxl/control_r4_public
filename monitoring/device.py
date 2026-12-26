# 功能与用途：在板端校验现场及会话条件，复用白名单中的设备维护和独立试验入口。
import subprocess
import sys
from pathlib import Path

from .catalog import MOTOR_TRIALS, READ_COMMANDS
from .sources import ROOT


READ_ARGV = {
    'motor_validate': ('bash', 'sim.sh', 'R5', 'hw', 'validate'),
    'motor_logs': ('journalctl', '-u', 'im6014-r5-servo.service', '-n', '45', '--no-pager'),
    'gas_status': ('bash', 'sim.sh', 'suction', 'status'),
    'gas_logs': ('journalctl', '-u', 'im6014-suction.service', '-n', '45', '--no-pager'),
    'scheduler_status': (sys.executable, 'scripts/r5_scheduler_trial.py', 'status'),
}


def command_result(argv):
    try:
        result = subprocess.run(argv, cwd=ROOT, capture_output=True, text=True, errors='replace', timeout=28)
    except subprocess.TimeoutExpired:
        return dict(ok=False, unknown=True, message='设备命令结果尚未确认，请查看实时状态；未自动重发')
    output = (result.stdout + ('\n'+result.stderr if result.stderr else '')).strip()[-12000:]
    return dict(ok=result.returncode == 0, output=output,
                message='命令已返回，请以实时状态为准' if result.returncode == 0 else '命令未正常完成，请查看返回和实时状态')


def inactive_motor(motor):
    result = subprocess.run(('systemctl', 'show', motor.UNIT, '--property=ActiveState', '--value'),
                            capture_output=True, text=True, timeout=3, check=True)
    return result.stdout.strip() in ('inactive', 'failed') and not Path(motor.SOCKET).exists()


def require_gas_idle(gas, *, stopping_monitor=False):
    from coordination.sequence import require

    require(gas.get('coils') == [False]*8 and not gas.get('relay_error'),
            '先确认继电器读回四泵四阀OFF')
    require(stopping_monitor or not gas.get('pressure_monitor_error'), '吸盘压力监测故障')
    for profile in ('stage', 'biped_stage'):
        stage = gas.get(profile, {})
        require(stage.get('active') is False and (stopping_monitor or not stage.get('fault')),
                '吸盘分段有活动许可或故障')


def checked_next(motor, current, args):
    from coordination.sequence import require

    require(current.get('stage_active') is True and current.get('stage_ready') is True and
            current.get('stage_run') == args['run'] and current.get('stage_gate') == args['gate'] and
            current.get('stage_profile') == args['profile'], '独立电机任务或等待点已变化')
    action = 'biped-next' if args['profile'] == 'r5_biped' else 'stage-next'
    reply = motor.call(f"{action} {args['session']} {args['run']} {args['gate']}")
    return dict(ok=True, message='电机已接受当前分段', output=reply)


def execute(request):
    from controllers.r5 import service as motor
    from coordination import job
    from coordination.ownership import control_lock
    from coordination.sequence import require
    from suction_app import manual as suction

    command, args = request['command'], request['args']
    if command == 'motor_once':
        from coordination.motor_only import start
        require(request['confirmed'] is True, '未确认现场独立承托条件')
        return start(args, request['expected_job'], request['received_at'])
    if command in READ_COMMANDS:
        return command_result(READ_ARGV[command])
    with control_lock():
        if command in ('motor_start', 'motor_home', 'motor_trial', 'motor_next', 'joint_release', 'joint_lock'):
            from controllers.r5 import emergency
            emergency.require_clear()
        task = job.status()
        require(task.get('job') == request['expected_job'] and not task.get('active'),
                '已有联合任务或任务已改变，请先核对任务状态')
        if command == 'gas_start':
            return command_result(('bash', 'sim.sh', 'suction', 'service-start'))
        if command in ('motor_service_stop', 'gas_service_stop'):
            require_gas_idle(suction.call()['status'], stopping_monitor=command == 'gas_service_stop')
            argv = ('R5', 'hw') if command == 'motor_service_stop' else ('suction',)
            return command_result(('bash', 'sim.sh', *argv, 'service-stop'))
        if command == 'gas_cancel':
            target = ('combined-biped', 'cancel') if args['profile'] == 'biped' else ('suction', 'stage', 'cancel')
            return command_result(('bash', 'sim.sh', *target))

        if command in ('motor_start', 'motor_check'):
            require(inactive_motor(motor), '此操作要求电机后台已停止')
            if command == 'motor_start':
                require_gas_idle(suction.call()['status'])
            return command_result(('bash', 'sim.sh', 'R5', 'hw', 'service-start' if command == 'motor_start' else 'check'))

        if command in ('gas_pump', 'gas_vent', 'gas_off'):
            motor.ensure_other_stopped()
            if not inactive_motor(motor):
                current = motor.status()
                motor.require_family(current)
                require(not current.get('stage_active') and current.get('state') in
                        ('WAIT', 'CURRENT_HOLD', 'MOTION_HOLD', 'MANUAL_HOLD', 'STAGE_COMPLETE', 'FAULT_HOLD'),
                        '请先让独立电机动作结束或保持，再手动操作吸盘')
            return command_result(('bash', 'sim.sh', 'suction', command[4:], str(args['cup'])))

        current = motor.status()
        motor.require_family(current)
        require(current.get('stage_session') == args['session'], '电机后台已更换，请查看新会话状态')
        if command == 'motor_hold':
            if 'run' in args:
                require(current.get('stage_active') is True and current.get('stage_run') == args['run'] and
                        current.get('stage_profile') in ('r5_single_leg', 'r5_biped', 'r5_single_swing', 'r5_motor_once'),
                        '独立电机分段已变化，请核对状态')
            bound = 'run' in args and current.get('stage_profile') == 'r5_motor_once'
            reply = motor.call(f"motor-once-hold {args['session']} {args['run']}" if bound else 'hold')
            if 'run' in args:
                try:
                    observed = motor.status()
                    confirmed = (observed.get('stage_session') == args['session'] and
                                 observed.get('state') == 'CURRENT_HOLD' and observed.get('stage_active') is False)
                except (OSError, ValueError, RuntimeError):
                    confirmed = False
                note = '独立电机分段已进入保持' if confirmed else '独立电机保持结果待核对'
                return dict(ok=confirmed, unknown=not confirmed, message=note, output=reply)
            return dict(ok=True, message='后台已响应保持请求，请核对当前状态', output=reply)
        motor.require_fault_policy(current)
        require(not current.get('fault_hold') and (command == 'motor_home' or not current.get('request_error')),
                '电机故障待处理')
        require_gas_idle(suction.call()['status'])
        if command == 'motor_next':
            return checked_next(motor, current, args)
        if command == 'motor_home':
            require(not current.get('stage_active') and current.get('state') in
                    ('WAIT', 'CURRENT_HOLD', 'MOTION_HOLD', 'MANUAL_HOLD', 'STAGE_COMPLETE', 'STAGE_BLOCKED', 'STICK_PARK'),
                    '请先让电机动作结束或保持，再回零')
            return command_result(('bash', 'sim.sh', 'R5', 'hw', 'home', '--no-watch'))
        if command == 'motor_trial':
            require(current.get('ready') is True and current.get('home_verified') is True and
                    current.get('state') == 'WAIT' and not current.get('stage_active'), '独立试验需要已回零的WAIT')
            return command_result(('bash', 'sim.sh', *MOTOR_TRIALS[args['trial']][1]))
        if command in ('joint_lock', 'joint_release'):
            joint = 'all' if args['joint'] == 'all' else f"J{args['joint']}"
            return command_result(('bash', 'sim.sh', 'R5', 'hw', command[6:], joint))
        raise ValueError('未知的设备操作')
