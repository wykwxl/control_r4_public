# 功能与用途：隔离执行网页控制请求，通过既有联合客户端操作并返回结果。
"""Isolated, single-threaded control client; the HTTP server never forks a job."""
import json
from pathlib import Path
import sys
import time

from .catalog import FREE_PROFILE, PROFILES

ROOT = Path(__file__).resolve().parents[1]


def start_options(request):
    if 'profile' not in request:
        if type(request['steps']) is not int or request['steps'] != 4:
            raise ValueError('单足联合任务只支持四腿一轮')
        return dict(manual=True, supported_test=True, steps=4)
    profile = PROFILES[request['profile']]
    if profile.biped:
        return dict(manual=True, supported_test=True, biped=True, cycles=request['cycles'],
                    lift_deg=profile.lift, swing_deg=profile.swing, biped_timing=profile.timing)
    options = dict(manual=True, supported_test=True, steps=4, lift70=profile.lift70)
    if profile.pid_trial:
        options['pid_trial'] = True
    if profile.swing_advance:
        options['swing_advance'] = True
    if 'auto_advance' in request:
        options['auto_advance'] = request['auto_advance']
    return options


def preflight(request):
    from coordination.board import Board, load_plan
    from coordination.biped_board import BipedBoard, load_plan as load_pair
    variant = None

    if request['profile'] == FREE_PROFILE:
        from coordination.free_plan import load_plan as load_free, parse_keys, require_motor
        from coordination.ownership import control_lock

        plan = load_free(parse_keys(request['keys'], request.get('free_variant')))
        with control_lock(), Board.installed() as board:
            _, state, _ = board.preflight()
            require_motor(state, plan.request)
        if plan.request.variant:
            variant = plan.request.label
    else:
        p = PROFILES[request['profile']]
        if p.biped:
            plan = load_pair(request['cycles'], lift_deg=p.lift, swing_deg=p.swing, timing=p.timing)
            with BipedBoard.installed() as board:
                _, state, _ = board.preflight()
            plan.require_motor_timing(state)
        else:
            if p.swing_advance:
                from coordination.board import load_single_swing_plan
                plan = load_single_swing_plan()
            else:
                plan = load_plan(4, lift70=p.lift70)
            with Board.installed() as board:
                _, motor, _ = board.preflight()
            if p.swing_advance:
                from coordination.board import require_single_swing_motor
                require_single_swing_motor(motor)
                variant = '70°随腿推进 · P003（四个抬升关节摆动Kp30/Kd0.4）· 14段'
            elif p.pid_trial:
                from coordination.pid_capture import PID_DEFAULT_VARIANT, PID_VARIANT_LABELS, require_pid_trial_motor
                require_pid_trial_motor(motor, PID_DEFAULT_VARIANT)
                variant = PID_VARIANT_LABELS[PID_DEFAULT_VARIANT]
    output = f"参考 {plan.path}\nSHA-256 {plan.sha}\n等待点 {list(plan.indices)}"
    if variant:
        output += '\n'+variant
    return dict(ok=True, message=f'起始状态就绪 · {variant}' if variant else '起始状态就绪', output=output)


def execute(request):
    from coordination import job
    from coordination.manual_control import request_advance
    from coordination.sequence import require
    operation = request['op']
    if operation == 'motor_reset':
        from monitoring import g20_reset
        return g20_reset.execute(request)
    if operation in ('start', 'preflight', 'next'):
        from controllers.r5 import emergency
        emergency.require_clear()
    if operation in ('start', 'preflight'):
        if 'received_at' in request:
            require(0 <= time.monotonic()-request['received_at'] <= 2, '任务请求已过期，请重新操作')
        current = job.status()
        require(not current.get('active'), '已有联合任务；继续当前任务或先停止推进')
        require(current.get('job') == request.get('expected_job'), '任务已更换，请刷新后再开始')
        if operation == 'preflight':
            return preflight(request)
        if request.get('profile') == FREE_PROFILE:
            from coordination.free_plan import parse_keys

            state = job.start_free(parse_keys(request['keys'], request.get('free_variant')))
        else:
            state = job.start(**start_options(request))
        message = ('任务已建立，条件满足后自动准备姿态，现场确认段等待放行'
                   if state.get('auto_advance') is True else '任务已建立，准备姿态也需单独放行')
        if state.get('pid_variant'):
            from coordination.pid_capture import PID_VARIANT_LABELS
            message = PID_VARIANT_LABELS[state['pid_variant']]+' · '+message
        return dict(ok=True, state=state, message=message)
    if operation == 'next':
        try:
            require(time.monotonic()-request['received_at'] <= .9, '放行请求处理过晚，未发送；请查看当前步骤')
            state = job.status()
            manual = state.get('manual', {})
            require(state.get('job') == request['job'] and manual.get('step') == request['step'] and
                    manual.get('offer') == request['offer'] and ('mode' not in request or state.get('mode') == request['mode']),
                    '任务或放行点已变化，未发送下一步')
        except Exception as error:
            return dict(ok=False, dispatched=False, message=str(error))
        try:
            reply = request_advance(state)
        except Exception as error:
            return dict(ok=False, unknown=True, message=str(error)+'；未自动重发')
        return dict(ok=reply.get('accepted') is True, dispatched=True,
                    message='当前一段已接受' if reply.get('accepted') else reply.get('reason', '未接受'), reply=reply)
    if operation == 'stop':
        before = job.status()
        state = job.stop(expected_job=request['job'])
        confirmed = job.stop_confirmed(state)
        note = '已取消推进，电机保持、泵阀保留当前输出' if before.get('active') else '本轮已结束，可以核对设备并恢复'
        if not confirmed:
            note = '联合推进已结束，保持或吸盘许可撤销尚待核对'
        return dict(ok=confirmed, state=state, message=note)
    if operation == 'device':
        from monitoring import device
        require(0 <= time.monotonic()-request['received_at'] <= 2, '设备请求已过期，请重新操作')
        return device.execute(request)
    raise ValueError('不支持的操作')


def main():
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT/'suction/src'))
    try:
        request = json.loads(sys.stdin.buffer.readline(8192))
        result = execute(request)
    except Exception as error:
        result = dict(ok=False, message=str(error))
    print(json.dumps(result, ensure_ascii=False, allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
