# 功能与用途：运行独立联合任务、日志和监护流程，处理工作进程失联并保持既有输出。
"""Finite detached job, journal and a separate supervisor for worker loss."""
import json
import os
import signal
import time
import uuid
from pathlib import Path

from .board import (Board, check_body_hold, freeze_owned_motor, load_plan, load_single_swing_plan,
                    pin_reference, require_single_swing_motor, retire_suction)
from controllers.r5 import emergency
from .ownership import control_lock, run_dir
from .pid_capture import PID_DEFAULT_VARIANT, PID_LOG_DIR, PID_VARIANT_LABELS, require_pid_trial_motor
from .sequence import OneLeg, finite, require
from .manual_control import MANUAL_MODES


ROOT = Path(__file__).resolve().parents[1]
# Board commissioning defaults. Gas writes occur only at stationary motor boundaries.
MONITOR_LIMIT_S = .8
GAS_WRITE_LIMIT_S = 2.8


def installed_board(mode):
    if mode == 'manual_biped':
        from .biped_board import BipedBoard
        return BipedBoard.installed()
    return Board.installed()


def read_state(directory):
    try:
        return json.loads((directory/'state.json').read_text(encoding='utf-8'))
    except FileNotFoundError:
        return dict(phase='IDLE', active=False)


def stop_file(directory, job):
    return directory/('stop-'+uuid.UUID(job).hex)


class Journal:
    def __init__(self, directory, state):
        self.directory, self.state = directory, state
        self.previous = None

    def publish(self, record=True):
        now = time.monotonic()
        self.state.update(heartbeat=now, wall_time_ns=time.time_ns())
        temp = self.directory/f'.state-{os.getpid()}.tmp'
        text = json.dumps(self.state, ensure_ascii=False, allow_nan=False)
        temp.write_text(text+'\n', encoding='utf-8')
        temp.replace(self.directory/'state.json')
        if record:
            with Path(self.state['log']).open('a', encoding='utf-8') as stream:
                stream.write(text+'\n')

    def observe(self, phase, motor_state, gas, action):
        stage = gas['stage']
        if phase == 'START_MOTOR':
            self.state['motor_requested'] = True
        if action and 'suction_command' in action:
            self.state['suction_requests'].append(action['request_id'])
        self.state.update(phase=phase, action=action, observed_at=stage['monotonic_s'], motor={
            key:motor_state[key] for key in ('state','source_phase','stage_session','stage_run','stage_gate','stage_kind','stage_ready',
                                  'stage_leg','stage_next_leg','index','completed_steps','error_deg','log',
                                  'fault_hold','fault_reason','request_error')
        }, suction={
            key:stage[key] for key in ('session','run','state_revision','command_seq','phase','body_ready','swing_ready','release_id','fault')
        }, pressures={key:dict(kpa=row['pressure_kpa'] if finite(row['pressure_kpa']) else None,
                               sample_at=row['sample_at'] if finite(row['sample_at']) else None, valid=row['valid'],
                               fresh=row['fresh'], ready=stage['cups'][key]['ready'], mode=stage['cups'][key]['mode'])
                      for key,row in gas['pressures'].items()},
            coils=gas['coils'], relay_error=gas['relay_error'], pressure_error=gas['pressure_monitor_error'],
            pressure_log=gas['pressure_log'], suction_event_log=gas['event_log'])
        self.state['motor'].update({key:motor_state[key] for key in
                                   ('q_deg','target_deg','torque_nm','load_nm','gate_stable_s','gate_reason',
                                    'gate_elapsed_s','support_speed_deg_s','support_margin_nm','dt_ms','work_ms',
                                    'control_sample','wire_kp','wire_kd','torque_demand_nm','torque_command_nm',
                                    'feedback_fresh_axes','channel_available','cycle_timing',
                                    'fault_last_reason','fault_count','fault_since_s','scheduler_trial','async_csv',
                                    'stage_profile','single_swing_parameter_profile',
                                    'stage_pid70_trial','j2_lift_bias_delta_nm','j6_lift_bias_delta_nm','j14_lift_bias_delta_nm')
                                   if key in motor_state})
        if self.state.get('mode') == 'manual_biped':
            self.state['motor'].update({key:motor_state[key] for key in
                                       ('stage_profile', 'stage_group', 'stage_next_group', 'completed_groups') if key in motor_state})
            self.state['suction'].update({key:stage[key] for key in
                                         ('profile', 'group', 'release_group', 'release_ids', 'support_ids',
                                          'supports_ready', 'last_transaction', 'last_fault') if key in stage})
        signature = (phase, motor_state['state'], motor_state['stage_gate'], stage['state_revision'], gas['pressures']['4']['sample_at'])
        self.publish(record=signature != self.previous or bool(action))
        self.previous = signature

    def terminal(self, phase, reason, anchor, cleanup, *, body_test=False):
        if cleanup:
            # Stop the referenced run while the exclusive lock is still held.
            if self.state.get('mode') == 'manual_biped':
                from .biped_board import BipedBoard
                motor_factory = lambda: BipedBoard(None, None)
                ok, note = freeze_owned_motor(anchor, board_factory=motor_factory) if self.state['motor_requested'] else (True, '本任务尚未请求电机起步')
            else:
                ok, note = freeze_owned_motor(anchor) if self.state['motor_requested'] else (True, '本任务尚未请求电机起步')
            self.state.update(hold_checked=ok, motor_hold=note)
            if self.state.get('mode') == 'manual_biped':
                ok, note = retire_suction(anchor, self.state['suction_requests'], board_factory=BipedBoard.installed)
            else:
                ok, note = retire_suction(anchor, self.state['suction_requests'])
            self.state.update(suction_retired=ok, suction_cancel=note)
        if body_test:
            try:
                require(self.state.get('hold_checked') is True and self.state.get('suction_retired') is True,
                        '推身试验保持或许可撤销未确认')
                motor_state, gas = check_body_hold(anchor)
                self.observe('BODY_HOLD_CHECK', motor_state, gas, None)
                self.state['body_end_checked'] = True
            except Exception as error:
                phase, reason = 'FAULT', '推身试验结束核对失败：'+str(error)
                self.state['body_end_checked'] = False
        self.state.update(active=False, phase=phase, reason=reason, action=None)
        if self.state.get('mode') in MANUAL_MODES and 'manual' in self.state:
            self.state['manual'].update(state=phase, ready=False, offer=None)
        self.publish()


def worker(journal, plan, anchor, parent):
    marker = stop_file(journal.directory, journal.state['job'])
    operator = None

    def checkpoint():
        if os.getppid() != parent:
            raise RuntimeError('联合监护进程退出')
        emergency.require_clear()
        if marker.exists():
            raise RuntimeError('收到联合停止请求')
        if operator is not None:
            operator.reject_pending()

    try:
        checkpoint()
        with installed_board(journal.state.get('mode')) as ports:
            if journal.state.get('mode') == 'manual_biped':
                from .biped_control import ManualBiped, BipedOperatorGate
                with BipedOperatorGate(journal) as operator:
                    ManualBiped(ports, plan, anchor, ports.policy.values, journal.observe, checkpoint,
                                operator=operator).run()
            elif journal.state.get('mode') in MANUAL_MODES:
                from .manual_control import ManualStaged, OperatorGate
                with OperatorGate(journal) as operator:
                    ManualStaged(ports, plan, anchor, ports.policy.values, journal.observe, checkpoint,
                                 operator=operator, pid_variant=journal.state.get('pid_variant')).run()
            else:
                OneLeg(ports, plan, anchor, ports.policy.values, journal.observe, checkpoint,
                       body_only=journal.state.get('mode') == 'body_test').run()
        checkpoint()
        return 0
    except BaseException as error:
        journal.state.update(reason=f'{type(error).__name__} {error}', action=None)
        if os.getppid() != parent:
            journal.terminal('FAULT', journal.state['reason'], anchor, cleanup=True)
        else:
            journal.publish()
        return 1


def supervise(journal, plan, anchor, drive=worker):
    """Only the worker advances motion. Join it before a fault/stop hold."""
    parent = os.getpid()
    marker = stop_file(journal.directory, journal.state['job'])
    stopping = False

    def stop_signal(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, stop_signal)
    pid = os.fork()
    if pid == 0:
        try:
            for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
                signal.signal(sig, signal.SIG_DFL)
            code = drive(journal, plan, anchor, parent)
        except BaseException:
            code = 1
        os._exit(code)
    exit_code = None
    reason = ''
    try:
        while True:
            child, status = os.waitpid(pid, os.WNOHANG)
            if child:
                exit_code = os.waitstatus_to_exitcode(status)
            current = read_state(journal.directory)
            if current.get('job') != journal.state['job']:
                raise RuntimeError('联合任务状态文件身份异常')
            journal.state = current
            if emergency.status()['latched'] is not False:
                stopping, reason = True, '电机软急停已锁定或状态不可读，终止推进。各轴卸力未确认'
                break
            if stopping or marker.exists():
                stopping, reason = True, '收到联合停止请求'
                break
            if exit_code is not None:
                break
            phase = current['phase']
            limit = GAS_WRITE_LIMIT_S if phase.startswith('SEND_') or phase == 'STARTING' else MONITOR_LIMIT_S
            if time.monotonic()-current['heartbeat'] > limit:
                reason = f'协调进程心跳超时 ({phase})'
                break
            time.sleep(.035)
    except BaseException as error:
        reason = f'联合监护异常 {error}'
    finally:
        if exit_code is None:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            os.waitpid(pid, 0)
        # The last intent may have been written just before cancellation.
        try:
            latest = read_state(journal.directory)
            if latest.get('job') == journal.state['job']:
                journal.state = latest
            else:
                journal.state['motor_requested'] = True
        except (OSError, ValueError):
            # Identity was fixed before fork. Probe only that session/run.
            journal.state['motor_requested'] = True
        body_test = journal.state.get('mode') == 'body_test'
        success = exit_code == 0 and journal.state['phase'] == ('BODY_TEST_DONE' if body_test else 'COMPLETE') and not reason
        if success:
            if body_test:
                journal.terminal('BODY_TEST_COMPLETE', '四吸推身试验结束，电机保持、四泵持续抽气；抬腿许可已取消',
                                 anchor, cleanup=True, body_test=True)
            else:
                if journal.state.get('mode') == 'manual_biped':
                    note=f"双足对角{journal.state['cycles']}周期完成，两组均落脚重抽确认；电机末态保持、四泵持续抽气"
                else:
                    note='四腿依次落脚并重抽确认，一轮完成，末态保持' if journal.state.get('steps')==4 else '左前落脚后四脚吸附均已确认，末态保持'
                journal.terminal('COMPLETE', note, anchor, cleanup=False)
        else:
            reason = reason or journal.state.get('reason') or f'协调进程意外退出 {exit_code}'
            journal.terminal('STOPPED' if stopping else 'FAULT', reason, anchor, cleanup=True)
        if journal.state.get('mode') in MANUAL_MODES:
            from .manual_control import remove_operator_socket
            remove_operator_socket(journal.directory, journal.state['job'])
        marker.unlink(missing_ok=True)


def start(allowance=None, plan_loader=None, *, manual=False, supported_test=False, steps=1,
          biped=False, cycles=2, lift_deg=None, swing_deg=None, lift70=False, biped_timing=None,
          auto_advance=False, pid_trial=False, pid_variant=None, swing_advance=False):
    require(manual is True and type(steps) is int and steps == (1 if biped else 4),
            '联合任务仅支持人工四腿接力或双足分组')
    if biped:
        from scripts.r5_biped_control import selected_swing
        swing_deg = selected_swing(lift_deg, swing_deg)
    return _start(allowance, plan_loader, manual=manual, supported_test=supported_test, steps=steps,
                  biped=biped, cycles=cycles, lift_deg=lift_deg, swing_deg=swing_deg, lift70=lift70,
                  biped_timing=biped_timing, auto_advance=auto_advance, pid_trial=pid_trial, pid_variant=pid_variant,
                  swing_advance=swing_advance)


def start_free(request):
    return _start(manual=True, supported_test=True, steps=len(request.round_starts)*4, free_request=request)


def _start(allowance=None, plan_loader=None, *, body_only=False, manual=False, supported_test=False, steps=1,
           biped=False, cycles=2, lift_deg=None, swing_deg=None, lift70=False, biped_timing=None,
           free_request=None, auto_advance=False, pid_trial=False, pid_variant=None, swing_advance=False):
    free = free_request is not None
    require(type(swing_advance) is bool and
            (not swing_advance or manual is True and supported_test is True and steps == 4 and
             not (free or biped or lift70 or body_only or auto_advance or pid_trial) and pid_variant is None),
            'P003随腿推进仅支持独立承托的人工四腿任务，不混用原70°/PID/自动/自由或双足档')
    require(type(auto_advance) is bool and
            (not auto_advance or (manual is True and supported_test is True and type(steps) is int and
                                  steps == 4 and not (free or biped or lift70 or body_only))),
            '自动推进仅适用于独立承托下的默认四腿接力')
    if free:
        require(manual and supported_test and not (body_only or biped or lift70) and allowance is None and
                4 <= steps <= 256 and steps % 4 == 0 and plan_loader is None, '自由联合仅接受独立承托下的完整四腿轮次')
    require(type(biped) is bool, '双足模式参数无效')
    require(type(lift70) is bool and (not lift70 or manual is True and not biped and not body_only),
            '70°抬腿档仅用于单足人工分段前进')
    require(type(pid_trial) is bool and
            (not pid_trial or (manual is True and supported_test is True and steps == 4 and
                               lift70 and not (free or biped or body_only))),
            '70° PID采集仅支持独立承托下的人工四腿70°任务')
    require(pid_variant is None or (pid_trial and isinstance(pid_variant, str) and pid_variant in PID_VARIANT_LABELS),
            'PID方案仅用于70° PID采集档')
    if pid_trial and pid_variant is None:
        pid_variant = PID_DEFAULT_VARIANT
    if biped:
        from embedded_sim.r5.biped.g2_cache import angles
        require(manual is True and supported_test is True and body_only is False and allowance is None and steps == 1 and
                type(cycles) is int and cycles in (2,4,8), '双足仅支持独立承托的人工2/4/8周期，不使用单足计数或位移放行')
        lift_deg, swing_deg = angles(lift_deg, swing_deg, biped_timing)
    else:
        require(lift_deg is None and swing_deg is None and biped_timing is None, '轨迹档位选择仅用于双足')
    require(type(body_only) is bool, '推身试验模式无效')
    require(type(manual) is bool and type(supported_test) is bool and not (body_only and manual), '人工模式参数无效')
    require(type(steps) is int and (free or steps in (1,4) and (manual or steps==1)), '四腿次数仅用于人工联合模式')
    require(not supported_test or manual, '承托测试选项只用于人工联合试验')
    if body_only:
        require(allowance is None, '推身试验不接受现场位移数值；本次仅在独立承托下验证推身')
    elif manual and supported_test:
        require(allowance is None, '人工承托试验不接受虚填的现场位移值')
    else:
        require(finite(allowance) and allowance > 0, '按现场几何验收启动需要有效的允许位移')
    directory = run_dir()
    with control_lock(exclusive=True, directory=directory):
        emergency.require_clear()
        token = uuid.uuid4().hex
        marker = stop_file(directory, token)
        log_dir = ('logs/combined_single_swing' if swing_advance else 'logs/combined_free' if free else
                   'logs/combined_biped' if biped else 'logs/combined')
        if pid_trial:
            log_dir = PID_LOG_DIR
        log = ROOT/log_dir/f'{time.strftime("%Y%m%d_%H%M%S")}_{token}.jsonl'
        log.parent.mkdir(parents=True, exist_ok=True)
        mode='body_test' if body_only else 'one_leg'
        if manual:
            mode='manual_four_legs' if steps==4 else 'manual_one_leg'
        if biped:
            mode='manual_biped'
        if free:
            mode='manual_free'
        if swing_advance:
            mode='manual_single_swing'
        state = dict(job=token, phase='CHECKING', active=True, reason='', action=None, steps=0 if body_only or biped else steps,
                     mode=mode, reference_steps=steps,
                     geometry_admission='supported_manual_trial' if supported_test else 'body_trial' if body_only else 'measured_allowance',
                     site_allowance_mm=allowance, log=str(log), motor_requested=False, suction_requests=[])
        if biped:
            state.update(cycles=cycles, groups=2*cycles, j2_lift_deg=lift_deg, j1_swing_deg=swing_deg, reference_steps=0,
                         physical_evidence='operator_confirmation_under_independent_support', measured_contact=False,
                         pressure_hold_policy='existing_soft_cup_policy')
            if biped_timing:
                state['timing'] = biped_timing
        if lift70:
            state['lift_profile'] = 'lift70'
        if swing_advance:
            state.update(swing_advance=True, motor_parameter_profile='P003',
                         coordination_profile='r5_single_swing', lift_profile='single_swing70',
                         physical_evidence='operator_confirmation_under_independent_support', measured_contact=False)
        if pid_trial:
            state.update(pid_trial=True, pid_variant=pid_variant)
        if auto_advance:
            state['auto_advance'] = True
        journal = Journal(directory, state)
        journal.publish()

        def checkpoint():
            emergency.require_clear()
            require(not marker.exists(), '收到联合停止请求')

        try:
            if free:
                from .free_plan import load_plan as load_free, require_motor as require_free_motor
                plan = load_free(free_request)
            elif plan_loader is not None:
                plan = plan_loader()
            elif biped:
                from .biped_board import load_plan as load_biped
                plan = load_biped(cycles, lift_deg=lift_deg, swing_deg=swing_deg, timing=biped_timing)
            elif swing_advance:
                plan = load_single_swing_plan()
            else:
                plan = load_plan(steps, lift70=lift70)
            if biped:
                require(getattr(plan, 'profile', '') == 'r5_biped' and plan.cycles == cycles and
                        plan.lift_deg == lift_deg and plan.swing_deg == swing_deg and plan.timing == biped_timing,
                        '双足参考模式、时序、周期数、J2抬腿或J1摆动幅值不符')
            elif swing_advance:
                require(getattr(plan, 'profile', '') == 'r5_single_swing' and plan.steps == 4 and
                        plan.motor_parameter_profile == 'P003' and plan.lift70,
                        '载入的随腿推进参考、四腿次数或P003参数身份不符')
                state['lift_joint_peaks_deg'] = plan.lift_joint_peaks_deg
            elif free:
                require(plan.profile == 'r5_free' and plan.request == free_request and plan.steps == steps,
                        '载入的自由参考与所选指令不符')
                state.update(free_order=plan.order, commands=plan.request.commands,
                             round_starts=plan.round_starts, free_variant=free_request.variant,
                             free_label=free_request.label)
            else:
                require(getattr(plan,'steps',1)==steps, '载入参考次数与所选人工/自动次数不符')
                require(getattr(plan,'profile',None) != 'r5_free', '自由参考须从combined-free启动')
                require(getattr(plan,'profile',None) != 'r5_single_swing', '随腿推进参考须显式选择--swing-advance')
                require(getattr(plan,'lift70',False) == lift70, '载入的单足抬腿档位与请求不符')
                require(not getattr(plan,'left_rear',False), '当前任务不支持左后单腿参考')
                if lift70:
                    state['lift_joint_peaks_deg'] = plan.lift_joint_peaks_deg
            if not body_only and not supported_test:
                plan.check_allowance(allowance)
            state['source_cache'] = plan.path
            plan = pin_reference(plan, directory)
            checkpoint()
            with installed_board(mode) as ports:
                anchor, motor_state, gas = ports.preflight(checkpoint)
            if pid_trial:
                require_pid_trial_motor(motor_state, pid_variant)
            if swing_advance:
                require_single_swing_motor(motor_state)
                anchor = dict(anchor, coordination_profile='r5_single_swing')
            if biped:
                plan.require_motor_timing(motor_state)
            if free:
                require_free_motor(motor_state, free_request)
            checkpoint()
            state.update(phase='STARTING', anchor=anchor, trajectory=plan.path, trajectory_sha256=plan.sha,
                         boundary_indices=plan.indices,
                         motor_config_file_sha256=plan.motor_config_sha, geometry_m=plan.geometry,
                         motor_log=motor_state['log'], pressure_log=gas['pressure_log'])
            journal.publish()
            pid = os.fork()
        except BaseException as error:
            phase = 'STOPPED' if marker.exists() or isinstance(error, KeyboardInterrupt) else 'FAULT'
            journal.terminal(phase, str(error), {}, cleanup=False)
            marker.unlink(missing_ok=True)
            raise
        if pid == 0:
            try:
                os.setsid()
                with open(os.devnull, 'r+b', buffering=0) as quiet:
                    for descriptor in (0,1,2):
                        os.dup2(quiet.fileno(), descriptor)
                journal.state['supervisor_pid'] = os.getpid()
                journal.publish()
                supervise(journal, plan, anchor)
            except BaseException:
                os._exit(1)
            os._exit(0)
        return dict(state, supervisor_pid=pid)


def status(directory=None):
    directory = directory or run_dir()
    # Read under a shared lock if there is no supervisor. This also prevents
    # a completed old record from being confused with a concurrent new job.
    try:
        with control_lock(directory=directory):
            current = read_state(directory)
            if current.get('active'):
                current.update(phase='INTERRUPTED', active=False, reason='联合进程已退出，电机保持与泵阀状态需现场核对')
            return current
    except BlockingIOError:
        return read_state(directory)


def stop(directory=None, *, expected_job=None):
    directory = directory or run_dir()
    current = status(directory)
    require(expected_job is None or current.get('job') == expected_job, '任务身份已变化，未停止另一任务')
    if not current['active']:
        return current
    token = current['job']
    stop_file(directory, token).touch(mode=0o600, exist_ok=True)
    deadline = time.monotonic()+5
    while time.monotonic() < deadline:
        current = status(directory)
        if current.get('job') != token:
            raise RuntimeError('原任务结束，后续任务具有独立身份')
        if not current['active']:
            return current
        time.sleep(.05)
    raise RuntimeError('联合停止已登记，完成状态尚待核对，请查 combined status')


def stop_confirmed(state):
    if state.get('active') is not False or state.get('phase') == 'INTERRUPTED':
        return False
    if state.get('phase') == 'FAULT' and (state.get('motor_requested') or state.get('suction_requests')):
        return state.get('hold_checked') is True and state.get('suction_retired') is True
    return state.get('hold_checked', True) is True and state.get('suction_retired', True) is True
