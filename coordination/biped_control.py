# 功能与用途：实现双足A/B组人工放行、双杯排气、连续摆腿及落脚重抽流程，不接管底层串口。
"""Operator-paced diagonal pairs using the current native and suction owners."""
import uuid

from suction_app.biped_stage_control import GROUPS
from suction_app.stage_control import release_pressure_ok

from .biped_board import biped_initial
from .manual_control import OperatorGate
from .sequence import IDS, OneLeg, feedback, finite, idle_suction_outputs, motor_health, require

MODE = 'manual_biped'
LABELS = {'A': '左前＋右后', 'B': '右前＋左后'}


def biped_program(cycles):
    require(type(cycles) is int and cycles in (2, 4, 8), '双足人工周期仅支持2/4/8')
    result = [dict(kind='position', label='准备姿态', motor_gate=0, group=None, cup_ids=[], human_confirmation=''),
              dict(kind='prepare', label='四杯抽气确认', motor_gate=1, group=None, cup_ids=list(IDS), human_confirmation='')]
    for index in range(2*cycles):
        group = ('A', 'B')[index % 2]
        label = f'第{index//2+1}周期 {group}组（{LABELS[group]}）'
        for kind, text, gate, confirmation in (
            ('release', '双杯排气确认', index+1, '确认机身独立承托、另一组两脚贴合支撑'),
            ('swing', '完整双足动作', index+1, '确认本组两脚已脱附、活动无阻挡且机身独立承托'),
            ('attach', '落脚后双杯重抽', index+2, '确认本组两脚均已落脚贴合、机身仍独立承托')):
            result.append(dict(kind=kind, label=label+'：'+text, motor_gate=gate,
                               group=group, cup_ids=list(GROUPS[group]), human_confirmation=confirmation))
    return tuple(result)


class BipedOperatorGate(OperatorGate):
    def begin(self, step):
        program = biped_program(self.journal.state['cycles'])
        require(type(step) is int and 0 <= step < len(program), '双足人工步骤越界')
        self.accepting = True
        self.journal.state.update(phase='MANUAL_WAIT', action=None)
        self.journal.state['manual'] = dict(step=step, total_steps=len(program), **program[step],
                                          state='WAIT_OPERATOR', ready=False, offer=None,
                                          waiting_since=self.clock(), waiting_s=0.,
                                          block_reason='正在核对双足当前条件', history=list(self.history))
        self.journal.publish()

    def handle(self, request):
        reply = super().handle(request)
        if reply.get('accepted'):
            current = self.journal.state['manual']
            current['operator_confirmation'] = dict(source='operator_enter', measured=False,
                                                     statement=current['human_confirmation'],
                                                     request_id=current['request_id'], at=current['accepted_at'],
                                                     independent_support_required=True)
            self.journal.publish()
        return reply

    def completed(self, control, motor, gas):
        current, now = self.journal.state['manual'], self.clock()
        self.history.append(dict(step=current['step'], label=current['label'], group=current['group'],
                                 cup_ids=current['cup_ids'], motor_gate=current['motor_gate'],
                                 request_id=current['request_id'], requested_at=current['requested_at'],
                                 accepted_at=current['accepted_at'], completed_at=now,
                                 waiting_s=current['waiting_s'], execution_s=max(0., now-current['accepted_at']),
                                 operator_confirmation=current.get('operator_confirmation')))
        current.update(state='STEP_DONE', ready=False, offer=None, completed_at=now, history=list(self.history))
        control.observe('MANUAL_STEP_DONE', motor, gas, dict(manual_step_complete=current['step']))

    def finished(self, control, motor, gas):
        count = 2+6*control.plan.cycles
        require(len(self.history) == count and [row['step'] for row in self.history] == list(range(count)) and
                motor['completed_groups'] == 2*control.plan.cycles and motor['completed_steps'] == control.plan.cycles and
                gas['stage']['body_ready'] is True, '双足人工记录、次数或四杯交接不完整')
        self.journal.state['manual'].update(state='COMPLETE', ready=False, offer=None)
        control.observe('COMPLETE', motor, gas, dict(completed_cycles=control.plan.cycles,
                                                    completed_groups=2*control.plan.cycles, manual_steps=count))


class ManualBiped(OneLeg):
    def __init__(self, *args, operator, **kwargs):
        super().__init__(*args, **kwargs)
        self.operator = operator
        self.group_index = 0
        self.requested_steps = self.plan.cycles

    @property
    def group(self):
        return ('A', 'B')[self.group_index % 2]

    @property
    def cups(self):
        return list(GROUPS[self.group])

    def inspect(self, phase):
        self.checkpoint()
        state = self.ports.motor_status()
        self.motor_at = self.clock()
        gas = self.ports.gas_status()
        self.checkpoint()
        self.observe(phase, state, gas, None)
        motor_health(state)
        self.plan.require_motor_timing(state)
        wanted = self.anchor['motor_run'] if self.started else self.anchor['motor_run']-1
        require((state['stage_session'], state['stage_run']) == (self.anchor['motor_session'], wanted),
                '双足电机会话/run已改变')
        if self.started:
            require(state['stage_mode'] is True and state['stage_cancelled'] is False and state.get('stage_profile') == 'r5_biped',
                    '双足电机分段已取消或被其他模式接管')
            if state['state'] != 'PREPARE_RUN':
                require(state['version'] == 'R5_2-1' and state['trajectory_path'] == self.plan.path and
                        state['requested_steps'] == self.plan.cycles and state['samples'] == self.plan.rows,
                        '双足实际轨迹/周期/样本数不符')
                require(not self.plan.timing or state.get('biped_timing') == self.plan.timing,
                        '双足后台实际时序与任务不符')
        stage = gas['stage']
        require(stage.get('profile') == 'r5_biped' and gas.get('other_stage_active') is False and
                (stage['session'], stage['run'], stage['command_seq'], gas['config_sha256'], stage['policy_sha256']) ==
                (self.anchor['suction_session'], self.gas_run, self.gas_seq,
                 self.anchor['suction_config'], self.anchor['suction_policy']), '双足吸盘会话、代次、配置或控制权改变')
        feedback(gas, self.clock(), self.policy)
        if self.cup_requests:
            require(stage['active'] is True and stage['cancelled'] is False, '双足气路已取消或被人工接管')
            require(all(stage['cups'][str(sid)]['request_id'] == rid for sid, rid in self.cup_requests.items()),
                    '双足当前杯输出来自其他请求')
        return state, gas

    def gate(self, motor, number):
        require(1 <= number <= len(self.plan.indices), '双足等待点越界')
        complete = number == len(self.plan.indices)
        kind = 'complete' if complete else 'ready_for_group' if number == 1 else 'landed_before_group'
        group = '' if number == 1 else ('A', 'B')[(number-2) % 2]
        next_group = '' if complete else ('A', 'B')[(number-1) % 2]
        allowed = ('STAGE_WAIT', 'STAGE_COMPLETE') if complete else ('STAGE_WAIT',)
        expected_phase = self.plan.phase_at(self.plan.indices[number-1])
        require(motor['state'] in allowed and motor.get('stage_profile') == 'r5_biped' and
                motor['stage_gate'] == number and motor['stage_kind'] == kind and
                motor['index'] == self.plan.indices[number-1] and motor['stage_leg'] == motor['stage_next_leg'] == -1 and
                motor['stage_active'] is (not complete) and motor['stage_waiting'] is (not complete) and
                motor['completed_groups'] == number-1 and motor['completed_steps'] == (number-1)//2 and
                motor['source_samples_sent'] == self.plan.indices[number-1]+1 and
                motor.get('stage_group') == group and motor.get('stage_next_group') == next_group and
                motor['source_phase'] in (expected_phase, 'STAGE_COMPLETE' if complete else expected_phase),
                f'双足第{number}个等待点/组别/原始样本或计数不符')
        if complete and motor['state'] == 'STAGE_COMPLETE':
            require(motor['motion_completed'] is True and motor['source_samples_sent'] == self.plan.rows,
                    '双足末态未执行全部原始样本')

    def pressure_mode(self, gas, vent=None, building=None):
        stage = gas['stage']
        released = list(GROUPS[vent]) if vent else []
        require(stage['release_group'] == vent and stage['release_ids'] == released, '双足排气组与当前段不符')
        skip = list(IDS) if building == 'all' else list(building or ())
        for slot, sid in enumerate(IDS):
            is_vent = sid in released
            cup = stage['cups'][str(sid)]
            require(gas['coils'][slot] is (not is_vent) and gas['coils'][slot+4] is is_vent and
                    cup['mode'] == ('vent' if is_vent else 'pump'), f'双足ID{sid}输出与阶段不符')
            if sid in skip:
                continue
            pressure = gas['pressures'][str(sid)]['pressure_kpa']
            retained = (release_pressure_ok(pressure, self.policy, holding=True) if is_vent else
                        not self.policy['attach_hold_pressure_check_enabled'] or pressure <= self.policy['attach_revoke_kpa'])
            require(cup['ready'] is True and retained, f'双足ID{sid}当前就绪已撤销')
        if building is None:
            require(stage['swing_ready' if vent else 'body_ready'] is True, '双足当前气路组许可撤销')

    def landing_settled(self, motor):
        if motor['stage_kind'] == 'complete' and motor['state'] != 'STAGE_COMPLETE':
            return False
        if motor['state'] == 'STAGE_WAIT' and motor['stage_ready'] is not True:
            return False
        demands, measured = motor.get('torque_demand_nm', []), motor.get('torque_nm', [])
        require(len(demands) == len(measured) == len(self.plan.budgets) == 16 and
                all(finite(v) for v in list(demands)+list(measured)), '双足实时力矩余量数据无效')
        margin = all(budget-max(abs(d), abs(t)) >= self.plan.headroom_fraction*budget
                     for budget, d, t in zip(self.plan.budgets, demands, measured))
        return super().landing_settled(motor) and margin

    def positioned(self, motor, gas):
        idle_suction_outputs(gas)
        if motor['stage_gate'] == 0:
            require(motor['stage_active'] is True and motor['state'] in ('PREPARE_RUN', 'BRIDGE', 'VERIFY_START', 'CSV', 'SUPPORT_WAIT'),
                    '双足准备姿态阶段被中断')
            return False
        self.gate(motor, 1)
        return motor['stage_ready'] is True

    def four_ready(self, motor, gas):
        self.gate(motor, 1)
        self.pressure_mode(gas, building='all')
        return motor['stage_ready'] is True and gas['stage']['body_ready'] is True

    def all_attached(self, motor, gas):
        self.gate(motor, self.group_index+1)
        self.pressure_mode(gas)
        return motor['stage_ready'] is True

    def swing_permitted(self, motor, gas):
        self.gate(motor, self.group_index+1)
        self.pressure_mode(gas, vent=self.group, building=self.cups)
        return motor['stage_ready'] is True and gas['stage']['swing_ready'] is True

    def landed(self, motor, gas):
        self.pressure_mode(gas, vent=self.group)
        require(gas['stage']['state_revision'] == self.motion_revision, '双足运动期间气路许可曾变化')
        before = self.group_index+1
        if motor['stage_gate'] == before:
            lower, upper = self.plan.indices[before-1:before+1]
            require(motor['stage_active'] is True and motor['stage_waiting'] is False and motor['state'] == 'CSV' and
                    lower <= motor['index'] <= upper and motor['source_phase'] == self.plan.phase_at(motor['index']),
                    '双足运动源索引、阶段或任务被改变')
            return False
        self.gate(motor, before+1)
        return self.landing_settled(motor)

    def attach_allowed(self, motor, gas):
        self.gate(motor, self.group_index+2)
        self.pressure_mode(gas, vent=self.group, building=self.cups)
        return self.landing_settled(motor)

    def reattached(self, motor, gas):
        self.gate(motor, self.group_index+2)
        self.pressure_mode(gas, building=self.cups)
        settled = self.landing_settled(motor)
        if not gas['stage']['body_ready']:
            return False
        self.pressure_mode(gas)
        return settled

    def motor_action(self, phase, command, motor, gas):
        self.observe(phase, motor, gas, dict(motor_command=command))
        self.checkpoint()
        fresh = self.ports.gas_status()
        feedback(fresh, self.clock(), self.policy)
        require(fresh.get('other_stage_active') is False and all(fresh['stage'][key] == gas['stage'][key]
                for key in ('session', 'run', 'state_revision', 'command_seq', 'policy_sha256')), '双足电机放行前气路许可改变')
        if phase == 'START_MOTOR':
            idle_suction_outputs(fresh)
        else:
            self.pressure_mode(fresh, vent=self.group)
        self.checkpoint()
        reply = self.ports.motor_action(command)
        self.observe(phase+'_ACK', motor, fresh, dict(motor_ack=reply))

    def gas_action(self, command, ids, gas):
        require(ids == (list(IDS) if command == 'prepare' else self.cups), '双足目标杯与当前组不符')
        motor = self.ports.motor_status()
        self.motor_at = self.clock()
        motor_health(motor)
        require((motor['stage_session'], motor['stage_run'], motor['trajectory_path']) ==
                (self.anchor['motor_session'], self.anchor['motor_run'], self.plan.path), '双足泵阀动作前电机任务改变')
        number = 1 if command == 'prepare' else self.group_index+(2 if command == 'attach' else 1)
        self.gate(motor, number)
        require(self.landing_settled(motor) if command == 'attach' else motor['stage_ready'] is True,
                '双足泵阀动作前停稳许可撤销')
        request = uuid.uuid4().hex
        self.observe('SEND_'+command.upper(), motor, gas,
                     dict(suction_command=command, ids=ids, group=None if command == 'prepare' else self.group, request_id=request))
        self.checkpoint()
        feedback(gas, self.clock(), self.policy)
        reply = self.ports.gas_action(command, ids, gas, request)
        result, stage = reply['result'], reply['status']['stage']
        self.gas_seq += 1
        if command == 'prepare':
            self.gas_run += 1
        require(result['profile'] == 'r5_biped' and result['stage_command'] == command and result['ids'] == ids and
                result['confirmed_ids'] == ids and result['stage_run'] == stage['run'] == self.gas_run and
                stage['session'] == self.anchor['suction_session'] and stage['command_seq'] == self.gas_seq,
                '双足气路动作回包身份异常')
        for sid in ids:
            require(stage['cups'][str(sid)]['request_id'] == request, f'双足ID{sid}输出确认号不符')
            self.cup_requests[sid] = request
        self.observe(command.upper()+'_ACK', motor, reply['status'],
                     dict(suction_ack=command, request_id=request, group=result['group'],
                          cup_confirmed_at=result['cup_outputs_confirmed_at'], writes=result['confirmed_writes']))

    def run(self):
        motor, gas = self.operator.wait(self, 0, lambda m, g: biped_initial(m, g, self.clock(), self.policy) == self.anchor)
        action = 'biped-start-g2' if self.plan.timing else 'biped-start'
        self.motor_action('START_MOTOR', f'{action} {self.plan.cycles} {self.plan.path}', motor, gas)
        self.started = True
        motor, gas = self.wait('POSITIONING', self.positioned, 90.)
        self.operator.completed(self, motor, gas)
        motor, gas = self.operator.wait(self, 1, self.positioned)
        self.gas_action('prepare', list(IDS), gas)
        motor, gas = self.wait('BUILD_FOUR', self.four_ready, self.plan.settle_timeout+4)
        self.operator.completed(self, motor, gas)
        for index in range(2*self.plan.cycles):
            self.group_index = index
            step = 2+3*index
            motor, gas = self.operator.wait(self, step, self.all_attached)
            self.gas_action('release', self.cups, gas)
            motor, gas = self.wait('VENT_PAIR', self.swing_permitted, self.plan.settle_timeout+4)
            self.operator.completed(self, motor, gas)
            motor, gas = self.operator.wait(self, step+1, self.swing_permitted)
            self.landing_pose = self.landing_since = None
            self.motion_revision = gas['stage']['state_revision']
            command = f"biped-next {motor['stage_session']} {motor['stage_run']} {motor['stage_gate']}"
            self.motor_action('START_PAIR', command, motor, gas)
            motor, gas = self.wait('SWING_PAIR', self.landed, self.plan.settle_timeout+10)
            self.operator.completed(self, motor, gas)
            motor, gas = self.operator.wait(self, step+2, self.attach_allowed)
            self.gas_action('attach', self.cups, gas)
            motor, gas = self.wait('REATTACH_PAIR', self.reattached, self.plan.settle_timeout+4)
            self.operator.completed(self, motor, gas)
        self.operator.finished(self, motor, gas)
