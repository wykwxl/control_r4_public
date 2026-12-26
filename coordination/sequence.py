# 功能与用途：定义单足联合流程、反馈健康及几何准入条件，组织准备、抽排气、摆腿和保持。
"""One forward FL cycle through the existing R5_1 and suction stage protocols."""
from dataclasses import dataclass
import math
import time
import uuid

from suction_app.stage_control import release_pressure_ok


IDS = (4, 8, 12, 16)
STAGED_LEG_ORDER = (0, 3, 1, 2)
FL = 4
POLL_S = .075
BODY_TEST_HOLD_S = 1.0


class Interlock(RuntimeError):
    pass


def require(condition, reason):
    if not condition:
        raise Interlock(reason)


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


@dataclass(frozen=True)
class Plan:
    path: str
    sha: str
    indices: tuple
    rows: int
    dwell: float
    error_deg: float
    speed_deg_s: float
    settle_timeout: float
    geometry: dict
    motor_config_sha: str = ''

    def check_allowance(self, millimetres):
        require(finite(millimetres) and millimetres > 0,
                '实机推身需要现场确认的密封允许位移 mm，先执行 combined check')
        for key in ('measured_support_drift_m', 'max_body_ik_residual_m'):
            value = self.geometry[key]*1000
            require(finite(value) and 0 <= value <= millimetres,
                    f'{key}={value:.3f} mm 超出现场限值 {millimetres:g} mm')


def motor_health(motor_state):
    require(motor_state.get('fault_hold') is False and not motor_state.get('request_error'),
            '电机故障或请求错误 '+str(motor_state.get('fault_reason') or motor_state.get('request_error') or motor_state.get('state')))
    require(motor_state.get('foc_confirmed') is True and motor_state.get('foc_ready') == 16, '16轴FOC尚未确认')
    for field, count in (('channel_available', 4), ('feedback_fresh_channels', 4), ('feedback_fresh_axes', 16)):
        bits = motor_state.get(field)
        require(isinstance(bits, list) and len(bits) == count and all(v == 1 for v in bits), '电机反馈异常 '+field)
    require(motor_state.get('manual_diagnostic_active') is False and motor_state.get('manual_home_required') is False and
            motor_state.get('support_gate_enabled') is True, '电机诊断状态或承重门不适合联合运行')


def feedback(gas, now, policy):
    stage = gas['stage']
    stamp = stage['monotonic_s']
    require(finite(stamp) and 0 <= now-stamp <= policy['pressure_max_age_seconds'], '吸盘状态时间陈旧')
    age = gas['relay_age_s']
    coils = gas['coils']
    require(not gas['relay_error'] and finite(age) and age >= 0 and
            age+now-stamp <= policy['relay_max_age_seconds'] and isinstance(coils, list) and
            len(coils) == 8 and all(type(bit) is bool for bit in coils), '泵阀八路读回异常或陈旧')
    require(not gas['pressure_monitor_error'] and not stage['fault'], '吸盘故障 '+str(stage['fault'] or gas['pressure_monitor_error']))
    for sid in IDS:
        row = gas['pressures'][str(sid)]
        require(row['valid'] is True and row['fresh'] is True and finite(row['pressure_kpa']) and
                abs(row['pressure_kpa']) <= 101 and finite(row['sample_at']) and
                0 <= now-row['sample_at'] <= policy['pressure_max_age_seconds'], f'ID{sid}压力无效或陈旧')


def idle_suction_outputs(gas):
    # Startup/positioning only: load-induced pressure is observed, not used
    # as an admission gate. Pump/vent motion permissions remain separate.
    require(gas['stage']['active'] is False and not any(gas['coils']), '起步姿态过渡需要吸盘任务空闲、四泵四阀OFF')


def initial(motor_state, gas, now, policy):
    motor_health(motor_state)
    require(motor_state['state'] == 'WAIT' and motor_state['home_verified'] is True and motor_state['ready'] is True and
            motor_state['stage_active'] is False, '电机需位于已回零的WAIT')
    feedback(gas, now, policy)
    idle_suction_outputs(gas)
    stage = gas['stage']
    require(isinstance(motor_state['stage_session'], str) and motor_state['stage_session'] and isinstance(stage['session'], str) and stage['session'],
            '缺少后台会话身份')
    for number in (motor_state['stage_run'], stage['run'], stage['command_seq']):
        require(type(number) is int and number >= 0, '后台运行计数无效')
    return dict(motor_session=motor_state['stage_session'], motor_run=motor_state['stage_run']+1,
                suction_session=stage['session'], suction_run=stage['run']+1, suction_seq=stage['command_seq'],
                suction_config=gas['config_sha256'], suction_policy=stage['policy_sha256'])


class OneLeg:
    def __init__(self, ports, plan, anchor, policy, observe, checkpoint, clock=time.monotonic, sleep=time.sleep,
                 *, body_only=False):
        require(type(body_only) is bool, '推身试验模式无效')
        self.ports, self.plan, self.anchor, self.policy = ports, plan, anchor, policy
        self.observe, self.checkpoint, self.clock, self.sleep = observe, checkpoint, clock, sleep
        self.started = False
        self.gas_run = anchor['suction_run']-1
        self.gas_seq = anchor['suction_seq']
        self.cup_requests = {}
        self.motion_revision = None
        self.landing_pose = None
        self.landing_since = None
        self.motor_at = None
        self.body_only = body_only
        self.body_hold_since = None
        self.requested_steps = 1
        self.swing_id = FL

    def inspect(self, phase):
        self.checkpoint()
        motor_state = self.ports.motor_status()
        self.motor_at = self.clock()
        gas = self.ports.gas_status()
        self.checkpoint()
        self.observe(phase, motor_state, gas, None)
        motor_health(motor_state)
        wanted = self.anchor['motor_run'] if self.started else self.anchor['motor_run']-1
        require(motor_state['stage_session'] == self.anchor['motor_session'] and motor_state['stage_run'] == wanted,
                '电机会话或分段任务已更换')
        if self.started:
            require(motor_state['stage_mode'] is True and motor_state['stage_cancelled'] is False, '电机分段已取消或被接管')
            if motor_state['state'] != 'PREPARE_RUN':
                require(motor_state['version'] == 'R5_1' and motor_state['trajectory_path'] == self.plan.path and
                        motor_state['requested_steps'] == self.requested_steps and motor_state['samples'] == self.plan.rows, '电机实际轨迹或步数与本次任务不符')
        stage = gas['stage']
        require((stage['session'], stage['run'], stage['command_seq'], gas['config_sha256'], stage['policy_sha256']) ==
                (self.anchor['suction_session'], self.gas_run, self.gas_seq, self.anchor['suction_config'],
                 self.anchor['suction_policy']), '吸盘会话、动作代次或配置改变，联合任务失去控制权')
        feedback(gas, self.clock(), self.policy)
        if self.cup_requests:
            require(stage['active'] is True and stage['cancelled'] is False, '吸盘分段被取消或人工接管')
            for sid, request in self.cup_requests.items():
                require(stage['cups'][str(sid)]['request_id'] == request, f'ID{sid}当前输出来自其他请求')
        return motor_state, gas

    def wait(self, phase, check, seconds):
        deadline = self.clock()+seconds
        while True:
            motor_state, gas = self.inspect(phase)
            require(self.clock() <= deadline, phase+'等待超时')
            if check(motor_state, gas):
                return motor_state, gas
            self.sleep(POLL_S)

    def gate(self, motor_state, number):
        expected_kind = ('ready_for_body', 'body_done_before_lift', 'complete')[number-1]
        complete = number == 3
        require(motor_state['state'] == ('STAGE_COMPLETE' if complete else 'STAGE_WAIT') and
                motor_state['stage_gate'] == number and motor_state['stage_kind'] == expected_kind and
                motor_state['index'] == self.plan.indices[number-1] and
                motor_state['stage_active'] is (not complete) and motor_state['stage_waiting'] is (not complete) and
                motor_state['stage_next_leg'] == (-1 if complete else 0) and motor_state['stage_leg'] == (0 if number == 2 else -1) and
                motor_state['completed_steps'] == int(complete), f'第{number}个电机等待点、腿、源索引或计数不符')
        if complete:
            require(motor_state['motion_completed'] is True and motor_state['source_samples_sent'] == self.plan.rows,
                    '电机末态源样本或完成标志不符')

    def pressure_mode(self, gas, vent=None, building=None):
        """Check the physical readback, individual evidence and aggregate permission."""
        stage = gas['stage']
        require(stage['release_id'] == vent, '指定排气脚与本阶段不符')
        for i, sid in enumerate(IDS):
            released = sid == vent
            cup = stage['cups'][str(sid)]
            require(gas['coils'][i] is (not released) and gas['coils'][i+4] is released and
                    cup['mode'] == ('vent' if released else 'pump'), f'ID{sid}泵阀输出与当前段不符')
            if sid == building or building == 'all':
                continue
            pressure = gas['pressures'][str(sid)]['pressure_kpa']
            good = (release_pressure_ok(pressure, self.policy, holding=True) if released else
                    not self.policy['attach_hold_pressure_check_enabled'] or pressure <= self.policy['attach_revoke_kpa'])
            require(cup['ready'] is True and good, f'ID{sid}在当前段失去压力就绪')
        if building is None:
            require(stage['swing_ready' if vent else 'body_ready'] is True, '联合运动中吸盘许可撤销')

    def motor_action(self, phase, command, motor_state, gas):
        self.observe(phase, motor_state, gas, dict(motor_command=command))
        self.checkpoint()
        # Final independent suction read after journaling. The motor validates
        # its own session/run/gate and live settling again on receipt.
        fresh = self.ports.gas_status()
        feedback(fresh, self.clock(), self.policy)
        for field in ('session', 'run', 'state_revision', 'command_seq', 'policy_sha256'):
            require(fresh['stage'][field] == gas['stage'][field], '电机放行前吸盘许可已改变 '+field)
        if phase == 'START_MOTOR':
            idle_suction_outputs(fresh)
        else:
            self.pressure_mode(fresh, self.swing_id if phase == 'START_SWING' else None)
        self.checkpoint()
        reply = self.ports.motor_action(command)
        self.observe(phase+'_ACK', motor_state, fresh, dict(motor_ack=reply, gate=motor_state['stage_gate']))

    def gas_gate(self, command):
        return {'prepare':1, 'release':2, 'attach':3}[command]

    def gas_action(self, command, ids, gas):
        require(not self.body_only or command == 'prepare', '推身试验不允许排气或摆腿交接')
        request = uuid.uuid4().hex
        # Re-read the motor on its pinned peer directly before requesting a
        # valve change. The suction server separately rechecks its own token.
        motor_state = self.ports.motor_status()
        self.motor_at = self.clock()
        motor_health(motor_state)
        require((motor_state['stage_session'], motor_state['stage_run'], motor_state['trajectory_path']) ==
                (self.anchor['motor_session'], self.anchor['motor_run'], self.plan.path), '泵阀交接前电机任务已改变')
        gate = self.gas_gate(command)
        self.gate(motor_state, gate)
        if command == 'prepare':
            require(motor_state['stage_ready'] is True, '建压前电机初始保持许可撤销')
        elif command == 'release':
            require(motor_state['gate_reason'] == 'stable_dwell' and motor_state['gate_stable_s'] >= self.plan.dwell,
                    '排气前推身停稳条件撤销')
            if getattr(self.plan, 'profile', None) in ('r5_free', 'r5_single_swing'):
                require(motor_state['stage_ready'] is True, '排气前联合电机停稳许可已撤销')
        else:
            require(self.landing_settled(motor_state), '恢复抽气前落脚收敛条件撤销')
        self.observe('SEND_'+command.upper(), motor_state, gas, dict(suction_command=command, ids=ids, request_id=request))
        self.checkpoint()
        feedback(gas, self.clock(), self.policy)
        reply = self.ports.gas_action(command, ids, gas, request)
        result, stage = reply['result'], reply['status']['stage']
        self.gas_seq += 1
        if command == 'prepare':
            self.gas_run += 1
        require(result['stage_command'] == command and result['ids'] == ids and
                result['stage_run'] == self.gas_run and stage['command_seq'] == self.gas_seq and
                stage['session'] == self.anchor['suction_session'] and stage['run'] == self.gas_run,
                '吸盘命令回包身份异常')
        for sid in ids:
            require(stage['cups'][str(sid)]['request_id'] == request, f'ID{sid}动作确认号不符')
            self.cup_requests[sid] = request
        self.observe(command.upper()+'_ACK', motor_state, reply['status'],
                     dict(suction_ack=command, request_id=request, confirmed_at=result['outputs_confirmed_at'],
                          confirmation_s=result['command_confirmation_s'], writes=result['confirmed_writes']))

    def run(self):
        motor_state, gas = self.inspect('PRECHECK')
        require(initial(motor_state, gas, self.clock(), self.policy) == self.anchor, '预检后后台身份改变')
        self.motor_action('START_MOTOR', f'stage-start 1 {self.plan.path}', motor_state, gas)
        self.started = True
        motor_state, gas = self.wait('POSITIONING', self.positioned, 90.)
        self.gas_action('prepare', list(IDS), gas)
        motor_state, gas = self.wait('BUILD_FOUR', self.four_ready, self.plan.settle_timeout+4)
        self.advance(1, motor_state, gas)
        motor_state, gas = self.wait('BODY_SHIFT', self.body_done, self.plan.settle_timeout+10)
        if self.body_only:
            motor_state, gas = self.wait('BODY_OBSERVE', self.body_hold_done,
                                         self.plan.settle_timeout+BODY_TEST_HOLD_S+2)
            self.observe('BODY_TEST_DONE', motor_state, gas,
                         dict(completed_steps=0, completed_body_shifts=1, hold_seconds=BODY_TEST_HOLD_S))
            return
        self.gas_action('release', [FL], gas)
        motor_state, gas = self.wait('VENT_FL', self.swing_permitted, self.plan.settle_timeout+4)
        self.advance(2, motor_state, gas)
        motor_state, gas = self.wait('SWING_FL', self.landed, self.plan.settle_timeout+10)
        self.gas_action('attach', [FL], gas)
        motor_state, gas = self.wait('REATTACH_FL', self.finished, self.plan.settle_timeout+4)
        self.observe('COMPLETE', motor_state, gas, dict(completed_steps=1))

    def advance(self, number, motor_state, gas):
        require(not self.body_only or number == 1, '推身试验不允许放行摆腿')
        self.gate(motor_state, number)
        require(motor_state['stage_ready'] is True, '电机继续许可已撤销')
        self.pressure_mode(gas, FL if number == 2 else None)
        permit = f"stage-next {motor_state['stage_session']} {motor_state['stage_run']} {motor_state['stage_gate']}"
        self.motion_revision = gas['stage']['state_revision']
        self.motor_action('START_BODY' if number == 1 else 'START_SWING', permit, motor_state, gas)

    def positioned(self, motor_state, gas):
        idle_suction_outputs(gas)
        if motor_state['stage_gate'] == 0:
            require(motor_state['stage_active'] is True and motor_state['state'] in
                    ('PREPARE_RUN','BRIDGE','VERIFY_START','SUPPORT_WAIT','CSV'), '起步段被中断 '+motor_state['state'])
            if motor_state['state'] in ('CSV','SUPPORT_WAIT'):
                require(0 <= motor_state['index'] <= self.plan.indices[0] and motor_state['completed_steps'] == 0,
                        '初始保持前源索引或计数异常')
            return False
        self.gate(motor_state, 1)
        return motor_state['stage_ready'] is True

    def four_ready(self, motor_state, gas):
        self.gate(motor_state, 1)
        self.pressure_mode(gas, building='all')
        return motor_state['stage_ready'] is True and gas['stage']['body_ready'] is True

    def between(self, motor_state, previous_gate):
        if motor_state['stage_gate'] != previous_gate:
            return False
        require(motor_state['stage_active'] is True and motor_state['stage_waiting'] is False and
                motor_state['state'] in ('CSV','SUPPORT_WAIT') and
                self.plan.indices[previous_gate-1] <= motor_state['index'] <= self.plan.indices[previous_gate],
                '运动段被接管、阻塞或源索引异常 '+motor_state['state'])
        phase, leg = motor_state['source_phase'], motor_state['stage_leg']
        if previous_gate == 1:
            require(phase in ('R5_STAGE_READY','body_shift','body_settle','R5_STAGE_BEFORE_LIFT') and
                    leg == (0 if phase == 'R5_STAGE_BEFORE_LIFT' else -1), '推身段出现非预期腿或源阶段')
        else:
            require(phase in ('R5_STAGE_BEFORE_LIFT','lift','travel','lower','touchdown',
                              'R5_STAGE_LANDING_SETTLE','R5_STAGE_LANDED','done') and
                    leg == (-1 if phase == 'done' else 0), '摆腿源阶段与左前排气脚不符')
        return True

    def body_done(self, motor_state, gas):
        self.pressure_mode(gas)
        require(gas['stage']['state_revision'] == self.motion_revision, '推身期间吸盘许可曾变化')
        if self.between(motor_state, 1):
            return False
        self.gate(motor_state, 2)
        # The same native settle timer keeps running during venting. The full
        # native stage_ready is sampled again when the swing is dispatched.
        return motor_state['gate_reason'] == 'stable_dwell' and motor_state['gate_stable_s'] >= self.plan.dwell

    def swing_permitted(self, motor_state, gas):
        self.gate(motor_state, 2)
        self.pressure_mode(gas, vent=FL, building=FL)
        return motor_state['stage_ready'] is True and gas['stage']['swing_ready'] is True

    def body_hold_done(self, motor_state, gas):
        # Keep the same four-cup permission throughout the native stationary
        # gate. This extra observation belongs only to the commissioning test.
        if not self.body_done(motor_state, gas) or motor_state['stage_ready'] is not True:
            self.body_hold_since = None
            return False
        if self.body_hold_since is None:
            self.body_hold_since = self.motor_at
        return self.motor_at-self.body_hold_since >= BODY_TEST_HOLD_S

    def landed(self, motor_state, gas):
        self.pressure_mode(gas, vent=FL)
        require(gas['stage']['state_revision'] == self.motion_revision, '摆腿期间吸盘许可曾变化')
        if self.between(motor_state, 2):
            if motor_state.get('source_phase') in ('R5_STAGE_LANDED','done'):
                self.landing_settled(motor_state)
            else:
                self.landing_pose = self.landing_since = None
            return False
        self.gate(motor_state, 3)
        return self.landing_settled(motor_state)

    def landing_settled(self, motor_state):
        # STAGE_COMPLETE exposes q and target, but its support_speed_deg_s
        # belongs to an earlier gate. Measure successive encoder snapshots
        # at the stationary tail, including its samples before completion.
        q, target = motor_state['q_deg'], motor_state['target_deg']
        require(len(q) == len(target) == 16 and all(finite(v) for v in list(q)+list(target)),
                '末态关节反馈无效')
        now = self.motor_at
        previous = self.landing_pose
        self.landing_pose = (now, tuple(q), tuple(target))
        if not finite(motor_state['error_deg']) or motor_state['error_deg'] > self.plan.error_deg:
            self.landing_since = None
            return False
        if previous is not None:
            stamp, last_q, last_target = previous
            dt = now-stamp
            excursion = max(abs(v-old) for v,old in zip(q,last_q))
            if not 0 <= dt <= .35 or tuple(target) != last_target or excursion > self.plan.speed_deg_s*dt+1e-8:
                self.landing_since = None
        if self.landing_since is None:
            self.landing_since = now
        return now-self.landing_since >= self.plan.dwell

    def finished(self, motor_state, gas):
        self.gate(motor_state, 3)
        self.pressure_mode(gas, building=FL)
        settled = self.landing_settled(motor_state)
        if not gas['stage']['body_ready']:
            return False
        self.pressure_mode(gas)
        return settled
