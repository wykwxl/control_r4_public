# 功能与用途：实现单腿或四腿逐段人工放行流程，绑定当前步骤并禁止重复或过期许可推进动作。
"""Finite one/four-leg operator pacing over existing motor/gas owners."""
import json
import math
import os
from pathlib import Path
import socket
import stat
import time
import uuid

from .ownership import run_dir
from .sequence import IDS, POLL_S, STAGED_LEG_ORDER, OneLeg, initial, require
from .pid_capture import PID_BASELINE, PID_VARIANT_LABELS


MANUAL_MODE = 'manual_one_leg'
MANUAL_MODES = (MANUAL_MODE, 'manual_four_legs', 'manual_biped', 'manual_free', 'manual_single_swing')
REQUEST_MAX_AGE_S = 1.0
LEGS = tuple(zip(STAGED_LEG_ORDER, IDS, ('左前','右后','右前','左后')))


def manual_legs(steps, left_rear=False):
    require(type(steps) is int and steps in (1,4) and (not left_rear or steps==1),
            '人工联合只接受单腿或完整4腿')
    return LEGS[-1:] if left_rear else LEGS[:steps]


def manual_program(steps, *, left_rear=False, free_order=(), swing_advance=False):
    require(type(swing_advance) is bool and
            (not swing_advance or steps == 4 and not (left_rear or free_order)), '随腿推进须为独立四腿任务')
    result = [dict(kind='position',label='准备姿态',cup_id=None,native_leg=-1,motor_gate=0),
              dict(kind='prepare',label='四杯抽气确认',cup_id=None,native_leg=-1,motor_gate=1)]
    if free_order or swing_advance:
        order = STAGED_LEG_ORDER if swing_advance else free_order
        require(steps == len(order) and steps % 4 == 0 and not left_rear, '联合参考需要完整四腿轮次')
        for number, native_leg in enumerate(order):
            leg, sid, label = LEGS[STAGED_LEG_ORDER.index(native_leg)]
            for kind, action, gate, confirmation in (
                ('release', '排气确认', number+1, '独立承托有效，允许目标杯排气'),
                ('swing', '抬腿、随腿推进机身并落脚' if swing_advance else '连续摆腿与落脚',
                 number+1, '目标杯已经实际脱附，三只支撑杯状态已核对'),
                ('attach', '重新抽气确认', number+2, '目标足已落稳，吸盘已贴合'),
            ):
                result.append(dict(kind=kind, label=label+action, cup_id=sid, native_leg=leg, motor_gate=gate,
                                   human_confirmation=confirmation))
        return tuple(result)
    for number,(leg,sid,label) in enumerate(manual_legs(steps,left_rear)):
        body_gate=2*number+1
        for kind,text,gate in (
            ('body','首次推身并停稳' if number==0 else '四吸推身，为'+label+'准备',body_gate),
            ('release',label+'排气确认',body_gate+1),
            ('swing',label+'连续摆腿与落脚',body_gate+1),
            ('attach',label+'重新抽气确认',body_gate+2)):
            result.append(dict(kind=kind,label=text,cup_id=sid,native_leg=leg,motor_gate=gate))
    return tuple(result)


STEPS = tuple(step['label'] for step in manual_program(1))

# Only the default four-leg job can opt into automatic releases. Each body
# shift follows a completed, operator-confirmed initial attach or reattach.
AUTO_STEPS = ('position', 'body')
RELAY_CONFIRMATIONS = {
    'prepare': '确认机身独立承托，四个吸盘均已贴合，允许四杯抽气',
    'release': '确认机身独立承托、其余三杯贴合支撑，允许目标杯排气',
    'swing': '确认目标杯已实际脱附、活动无阻挡，且其余三杯贴合支撑',
    'attach': '确认目标足已落脚贴合，机身仍独立承托，允许目标杯重抽',
}


def operator_socket(directory, job):
    return Path(directory)/('enter-'+uuid.UUID(job).hex+'.sock')


def remove_operator_socket(directory, job):
    path = operator_socket(directory, job)
    try:
        info = path.lstat()
    except FileNotFoundError:
        return
    # Never remove a substituted regular file or symlink during cleanup.
    if stat.S_ISSOCK(info.st_mode) and info.st_uid == os.geteuid():
        path.unlink(missing_ok=True)


class OperatorGate:
    """Only a current ready offer can be consumed, once. No queued advances."""
    def __init__(self, journal, clock=time.monotonic):
        self.journal, self.clock = journal, clock
        self.path = operator_socket(journal.directory, journal.state['job'])
        self.socket = None
        self.accepting = False
        self.history = []

    def __enter__(self):
        channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            channel.bind(str(self.path))
            self.path.chmod(0o600)
            channel.setblocking(False)
        except BaseException:
            channel.close()
            raise
        self.socket = channel
        self.journal.state['operator_socket'] = str(self.path)
        return self

    def __exit__(self, *_):
        if self.socket is not None:
            self.socket.close()
            self.socket = None
        remove_operator_socket(self.journal.directory, self.journal.state['job'])

    def begin(self, step):
        program = manual_program(self.journal.state.get('steps',1), left_rear=self.journal.state.get('left_rear',False),
                                 free_order=self.journal.state.get('free_order', ()),
                                 swing_advance=self.journal.state.get('swing_advance', False))
        require(type(step) is int and 0<=step<len(program), '人工步骤越界')
        entry = program[step]
        if self.journal.state.get('auto_advance') is True:
            kind = entry['kind']
            entry.update(automatic=kind in AUTO_STEPS, human_confirmation=RELAY_CONFIRMATIONS.get(kind, ''))
        self.accepting = not entry.get('automatic', False)
        self.journal.state.update(phase='MANUAL_WAIT', action=None)
        self.journal.state['manual'] = dict(step=step, total_steps=len(program), **entry, state='WAIT_OPERATOR',
                                          ready=False, offer=None, waiting_since=self.clock(),
                                          waiting_s=0., block_reason='正在核对当前条件', history=list(self.history))
        self.journal.publish()

    def offer(self, ready, reason):
        current = self.journal.state['manual']
        before = current['ready'], current['offer'], current['block_reason']
        if not ready:
            current['offer'] = None
        elif not current['ready'] or current['offer'] is None:
            current['offer'] = uuid.uuid4().hex
        current.update(ready=bool(ready), block_reason='' if ready else reason,
                       waiting_s=max(0., self.clock()-current['waiting_since']))
        if before != (current['ready'], current['offer'], current['block_reason']):
            self.journal.publish()

    def handle(self, request):
        """Validate against the most recently checked live offer, before any action."""
        current = self.journal.state.get('manual', {})
        now = self.clock()
        request_id = request.get('request_id') if isinstance(request, dict) else None
        reply = dict(ok=False, accepted=False, job=self.journal.state['job'],
                     request_id=request_id if isinstance(request_id,str) and len(request_id)<=128 else None)
        reason = None
        if not isinstance(request, dict) or set(request) != {'action','job','step','offer','request_id','sent_at'}:
            reason = 'Enter请求格式不符'
        elif request['job'] != self.journal.state['job']:
            reason = 'Enter属于另一任务'
        elif not isinstance(request['request_id'], str) or len(request['request_id']) != 32:
            reason = 'Enter请求号无效'
        elif (type(request['sent_at']) not in (int,float) or not math.isfinite(request['sent_at']) or
              not 0 <= now-request['sent_at'] <= REQUEST_MAX_AGE_S):
            reason = 'Enter请求已过期或时间无效'
        elif request['action'] != 'advance' or type(request['step']) is not int:
            reason = 'Enter动作或步骤无效'
        elif not self.accepting or current.get('state') != 'WAIT_OPERATOR':
            reason = '当前动作尚在执行；按键未排队'
        elif not current.get('ready') or not current.get('offer'):
            reason = '当前条件未就绪；按键未排队'
        elif request['step'] != current['step'] or request['offer'] != current['offer']:
            reason = '旧步骤、重复按键或已撤销的Enter许可；未排队'
        if reason:
            reply['reason'] = reason
            self.journal.state['operator_last_rejected'] = dict(reason=reason, request_id=reply['request_id'], received_at=now)
            self.journal.publish()
            return reply
        self._accept(request['request_id'], request['sent_at'], now)
        reply.update(ok=True, accepted=True, step=current['step'], accepted_at=now)
        return reply

    def _accept(self, request_id, requested_at, now, *, automatic=False):
        # Retire the offer and log acceptance before acknowledging or dispatching.
        current = self.journal.state['manual']
        self.accepting = False
        current.update(state='EXECUTING', ready=False, offer=None, accepted_at=now,
                       waiting_s=max(0., now-current['waiting_since']),
                       request_id=request_id, requested_at=requested_at)
        if self.journal.state.get('auto_advance') is True:
            current['advance_source'] = 'automatic' if automatic else 'operator'
            if not automatic and current.get('human_confirmation'):
                current['operator_confirmation'] = dict(source='operator_enter', measured=False,
                                                         statement=current['human_confirmation'],
                                                         request_id=request_id, at=now)
        action = 'automatic_advance' if automatic else 'operator_advance'
        self.journal.state['action'] = {action: request_id, 'step': current['step']}
        self.journal.publish()

    def service_pending(self):
        accepted = False
        if self.socket is None:
            return False
        for _ in range(8):
            try:
                packet, _, flags, peer = self.socket.recvmsg(4096)
            except BlockingIOError:
                break
            try:
                if flags & socket.MSG_TRUNC:
                    raise ValueError('truncated request')
                request = json.loads(packet.decode('utf-8'))
            except (ValueError, UnicodeError):
                request = None
            reply = self.handle(request)
            accepted = accepted or reply['accepted']
            try:
                self.socket.sendto(json.dumps(reply, ensure_ascii=False).encode(), peer)
            except (OSError, TypeError):
                pass  # A lost operator ACK never retries or undoes an accepted action.
        return accepted

    def reject_pending(self):
        if not self.accepting:
            self.service_pending()

    def wait(self, control, step, check):
        self.begin(step)
        try:
            while True:
                current = self.journal.state['manual']
                current['waiting_s'] = max(0., self.clock()-current['waiting_since'])
                motor, gas = control.inspect('MANUAL_WAIT')
                ready = check(motor, gas)
                reason = (f"等待条件：电机{motor['state']}，误差{motor['error_deg']:.3f}°，"
                          f"边界原因{motor.get('gate_reason','-')}；{current['label']}")
                if current.get('automatic'):
                    if ready:
                        control.checkpoint()
                        now = self.clock()
                        self._accept(uuid.uuid4().hex, now, now, automatic=True)
                        return motor, gas
                    self.offer(False, reason)
                else:
                    self.offer(ready, reason)
                    if self.service_pending():
                        return motor, gas
                # Keep checking the live permit while waiting for a release.
                control.sleep(POLL_S)
        finally:
            self.accepting = False

    def completed(self, control, motor, gas):
        current = self.journal.state['manual']
        completed_at = self.clock()
        self.history.append(dict(step=current['step'], label=current['label'], request_id=current['request_id'],
                                 cup_id=current.get('cup_id'), native_leg=current.get('native_leg'),
                                 motor_gate=current.get('motor_gate'),
                                 requested_at=current['requested_at'], accepted_at=current['accepted_at'],
                                 waiting_s=current['waiting_s'], completed_at=completed_at,
                                 execution_s=max(0., completed_at-current['accepted_at'])))
        if 'advance_source' in current:
            self.history[-1]['advance_source'] = current['advance_source']
        if 'operator_confirmation' in current:
            self.history[-1]['operator_confirmation'] = current['operator_confirmation']
        current.update(state='STEP_DONE', ready=False, offer=None, completed_at=completed_at,
                       history=list(self.history))
        control.observe('MANUAL_STEP_DONE', motor, gas, dict(manual_step_complete=current['step']))

    def finished(self, control, motor, gas):
        steps_per_leg = 3 if self.journal.state.get('mode') in ('manual_free', 'manual_single_swing') else 4
        require(len(self.history)==2+steps_per_leg*control.requested_steps and
                [row['step'] for row in self.history]==list(range(len(self.history))) and
                motor['completed_steps']==control.requested_steps, '人工动作记录或完成次数不完整')
        self.journal.state['manual'].update(state='COMPLETE', ready=False, offer=None)
        control.observe('COMPLETE', motor, gas, dict(completed_steps=control.requested_steps, manual_steps=len(self.history)))


class ManualStaged(OneLeg):
    def __init__(self, *args, operator, pid_variant=None, **kwargs):
        super().__init__(*args, **kwargs)
        require(not self.body_only, '人工闭环不能作为body-test运行')
        self.operator = operator
        self.requested_steps = getattr(self.plan,'steps',1)
        self.left_rear = getattr(self.plan,'left_rear',False)
        self.free = getattr(self.plan, 'profile', None) == 'r5_free'
        self.swing_advance = getattr(self.plan, 'profile', None) == 'r5_single_swing'
        self.no_body = self.free or self.swing_advance
        require(not self.swing_advance or self.requested_steps == 4 and
                getattr(self.plan, 'motor_parameter_profile', None) == 'P003' and not self.left_rear,
                '随腿推进参考须为独立P003四腿任务')
        require(pid_variant is None or
                (pid_variant in PID_VARIANT_LABELS and self.requested_steps == 4 and
                 getattr(self.plan, 'lift70', False) and not (self.no_body or self.left_rear)),
                '电机PID方案须对应四腿70°参考')
        self.pid_variant = pid_variant
        if self.free:
            self.legs = tuple(LEGS[STAGED_LEG_ORDER.index(leg)] for leg in self.plan.order)
        else:
            self.legs = manual_legs(self.requested_steps,self.left_rear)
        require(type(self.requested_steps) is int and self.requested_steps == len(self.legs) and
                len(self.plan.indices) == (self.requested_steps if self.no_body else 2*self.requested_steps)+1,
                '人工参考腿数或等待点数量不符')
        self.leg_index = 0

    @property
    def body_gate(self):
        return self.leg_index+1 if self.no_body else 2*self.leg_index+1

    @property
    def lift_gate(self):
        return self.body_gate if self.no_body else self.body_gate+1

    @property
    def land_gate(self):
        return self.lift_gate+1

    def gate(self, motor, number, *, settling=False):
        require(1<=number<=len(self.plan.indices), '电机等待点越界')
        self.check_single_swing_identity(motor)
        if self.pid_variant is not None:
            require(motor.get('stage_pid70_trial', PID_BASELINE) == self.pid_variant,
                    '电机实际PID方案与联合任务不符')
        complete = number==len(self.plan.indices)
        count = (number-1)//2
        if self.no_body:
            count = number-1
            profile = 'r5_single_swing' if self.swing_advance else 'r5_free'
            require(motor.get('stage_profile') == profile, '电机实际分段类型与联合参考不符')
            ready_phase = 'R5_STAGE_READY' if self.swing_advance else self.plan.request.ready_phase
            landed_phase = 'R5_STAGE_LANDED' if self.swing_advance else self.plan.request.landed_phase
            if complete:
                kind,phase,leg,next_leg='complete','done',-1,-1
            elif number==1:
                kind,phase,leg,next_leg='ready_for_swing',ready_phase,-1,self.legs[0][0]
            else:
                kind,phase,leg,next_leg='landed_before_swing',landed_phase,self.legs[count-1][0],self.legs[count][0]
        elif number==1:
            kind,phase,leg,next_leg='ready_for_body','R5_STAGE_READY',-1,self.legs[0][0]
        elif complete:
            kind,phase,leg,next_leg='complete','done',-1,-1
        elif number%2==0:
            leg=self.legs[number//2-1][0]
            kind,phase,next_leg='body_done_before_lift','R5_STAGE_BEFORE_LIFT',leg
        else:
            leg=self.legs[count-1][0]
            kind,phase,next_leg='landed_before_body','R5_STAGE_LANDED',self.legs[count][0]
        # Native reports the final CSV phase on entry, then the terminal state
        # as source_phase on later hold cycles. Both identify this final gate.
        phase_matches=motor['source_phase']==phase or (complete and motor['source_phase']=='STAGE_COMPLETE')
        require(motor['state']==('STAGE_COMPLETE' if complete and not settling else 'STAGE_WAIT') and
                motor.get('stage_left_rear',False) is self.left_rear and
                motor['stage_gate']==number and motor['stage_kind']==kind and phase_matches and
                motor['index']==self.plan.indices[number-1] and motor['stage_leg']==leg and
                motor['stage_next_leg']==next_leg and motor['completed_steps']==count and
                motor['stage_active'] is (not complete) and motor['stage_waiting'] is (not complete) and
                motor['source_samples_sent']==self.plan.indices[number-1]+1,
                f'第{number}个电机等待点、腿序、样本或次数不符'
                f"（state={motor['state']}, source_phase={motor['source_phase']}）")
        if complete:
            require(motor['motion_completed'] is (not settling) and motor['source_samples_sent']==self.plan.rows,
                    '四腿/单腿末态源样本未全部执行')

    def check_single_swing_identity(self, motor):
        if self.free:
            require(motor.get('free_v3_active', False) is bool(self.plan.request.variant),
                    '自由任务实际PD档与所选参考不符')
        if self.swing_advance:
            require(motor.get('stage_profile') == 'r5_single_swing' and
                    motor.get('single_swing_parameter_profile') == 'P003' and
                    motor.get('stage_pid70_trial', PID_BASELINE) == PID_BASELINE,
                    '随腿推进的原生任务或P003参数身份已改变')

    def gas_gate(self, command):
        return {'prepare':1,'release':self.lift_gate,'attach':self.land_gate}[command]

    def gas_action(self, command, ids, gas):
        require(ids==(list(IDS) if command=='prepare' else [self.swing_id]),
                '目标吸盘与当前腿序不符；未发送泵阀动作')
        return super().gas_action(command,ids,gas)

    def ready_for_body(self, motor, gas):
        self.gate(motor,self.body_gate)
        self.pressure_mode(gas)
        return motor['stage_ready'] is True

    def advance(self, number, motor, gas):
        require(number in (self.body_gate,self.lift_gate), '当前腿继续许可编号不符')
        self.gate(motor,number)
        require(motor['stage_ready'] is True, '电机继续许可已撤销')
        swing=number==self.lift_gate
        self.pressure_mode(gas,self.swing_id if swing else None)
        self.motion_revision=gas['stage']['state_revision']
        name='stage-next-single-swing' if self.swing_advance else 'free-next' if self.free else 'stage-next'
        command=f"{name} {motor['stage_session']} {motor['stage_run']} {number}"
        self.motor_action('START_SWING' if swing else 'START_BODY',command,motor,gas)

    def between(self, motor, previous_gate):
        self.check_single_swing_identity(motor)
        if motor['stage_gate']!=previous_gate:
            return False
        require(motor['stage_active'] is True and motor['stage_waiting'] is False and
                motor.get('stage_left_rear',False) is self.left_rear and
                motor['state'] in ('CSV','SUPPORT_WAIT') and
                self.plan.indices[previous_gate-1]<=motor['index']<=self.plan.indices[previous_gate],
                '当前段被中断或源索引异常 '+motor['state'])
        phase,leg=motor['source_phase'],motor['stage_leg']
        target_leg=self.legs[self.leg_index][0]
        if self.no_body:
            profile = 'r5_single_swing' if self.swing_advance else 'r5_free'
            require(motor.get('stage_profile') == profile, '联合的电机分段类型已更换')
            ready_phase = 'R5_STAGE_READY' if self.swing_advance else self.plan.request.ready_phase
            landed_phase = 'R5_STAGE_LANDED' if self.swing_advance else self.plan.request.landed_phase
            entry_phase = landed_phase if self.leg_index else ready_phase
            entry_leg = self.legs[self.leg_index-1][0] if self.leg_index else -1
            if motor['index'] == self.plan.indices[previous_gate-1]:
                require((phase,leg,motor['completed_steps']) == (entry_phase,entry_leg,self.leg_index),
                        '首帧尚未推进时的落脚保持状态异常')
            else:
                require(phase in ('lift','travel','lower','touchdown','R5_STAGE_LANDING_SETTLE',landed_phase,'done') and
                        leg==(-1 if phase=='done' else target_leg) and
                        motor['completed_steps'] in (self.leg_index,self.leg_index+1) and
                        (phase!='done' or self.leg_index+1==self.requested_steps), '自由摆腿与已排气吸盘或计数不符')
        elif previous_gate==self.body_gate:
            allowed={'body_shift','body_settle','R5_STAGE_BEFORE_LIFT',
                     'R5_STAGE_READY' if self.leg_index==0 else 'R5_STAGE_LANDED'}
            expected_leg=(target_leg if phase=='R5_STAGE_BEFORE_LIFT' else
                          self.legs[self.leg_index-1][0] if phase=='R5_STAGE_LANDED' and self.leg_index else -1)
            require(phase in allowed and leg==expected_leg and motor['completed_steps']==self.leg_index,
                    '推身阶段、腿序或完成次数异常')
        else:
            require(phase in ('R5_STAGE_BEFORE_LIFT','lift','travel','lower','touchdown',
                              'R5_STAGE_LANDING_SETTLE','R5_STAGE_LANDED','done') and
                    leg==(-1 if phase=='done' else target_leg) and
                    motor['completed_steps'] in (self.leg_index,self.leg_index+1) and
                    (phase!='done' or self.leg_index+1==self.requested_steps),
                    '摆腿阶段与已排气脚或完成次数不符')
        return True

    def body_done(self, motor, gas):
        self.pressure_mode(gas)
        require(gas['stage']['state_revision']==self.motion_revision, '推身期间吸盘许可曾变化')
        if self.between(motor,self.body_gate):
            return False
        self.gate(motor,self.lift_gate)
        return motor['gate_reason']=='stable_dwell' and motor['gate_stable_s']>=self.plan.dwell

    def body_settled(self, motor, gas):
        return self.body_done(motor, gas) and motor['stage_ready'] is True

    def swing_permitted(self, motor, gas):
        self.gate(motor,self.lift_gate)
        self.pressure_mode(gas,vent=self.swing_id,building=self.swing_id)
        return motor['stage_ready'] is True and gas['stage']['swing_ready'] is True

    def landing_settled(self, motor):
        settled=super().landing_settled(motor)
        return settled and (motor['state']!='STAGE_WAIT' or motor['stage_ready'] is True)

    def landed(self, motor, gas):
        self.pressure_mode(gas,vent=self.swing_id)
        require(gas['stage']['state_revision']==self.motion_revision, '摆腿期间吸盘许可曾变化')
        if self.between(motor,self.lift_gate):
            if motor['source_phase'] in ('R5_STAGE_LANDED','R5_STAGE_FREE_LANDED','R5_STAGE_V3_LANDED','done'):
                self.landing_settled(motor)
            else:
                self.landing_pose=self.landing_since=None
            return False
        if self.no_body and self.land_gate==len(self.plan.indices) and motor['state']=='STAGE_WAIT':
            self.gate(motor,self.land_gate,settling=True)
            return False
        self.gate(motor,self.land_gate)
        return self.landing_settled(motor)

    def attach_allowed(self, motor, gas):
        self.gate(motor, self.land_gate)
        # The swing already finished and settled. The landed cup is not a
        # support cup yet; do not demand its vent permit during operator pause.
        self.pressure_mode(gas, vent=self.swing_id, building=self.swing_id)
        return self.landing_settled(motor)

    def reattached(self, motor, gas):
        self.gate(motor,self.land_gate)
        self.pressure_mode(gas,building=self.swing_id)
        settled=self.landing_settled(motor)
        if not gas['stage']['body_ready']:
            return False
        self.pressure_mode(gas)
        return settled

    def run(self):
        def starting_identity(motor, gas):
            current = initial(motor, gas, self.clock(), self.policy)
            if self.swing_advance:
                require(self.anchor.get('coordination_profile') == 'r5_single_swing', '随腿推进任务归属缺失')
                current['coordination_profile'] = 'r5_single_swing'
            return current == self.anchor
        motor, gas = self.operator.wait(self, 0, starting_identity)
        if self.swing_advance:
            start = 'stage-start-single-swing'
        elif self.free:
            start = ('free-v3-start ' if self.plan.request.variant else 'free-start ')+''.join(map(str, self.plan.round_starts))
        elif self.pid_variant not in (None, PID_BASELINE):
            start = f'stage-start-pid70 {self.pid_variant}'
        else:
            start = 'stage-start-left-rear' if self.left_rear else f'stage-start {self.requested_steps}'
        self.motor_action('START_MOTOR', f'{start} {self.plan.path}', motor, gas)
        self.started = True
        motor, gas = self.wait('POSITIONING', self.positioned, 90.)
        self.operator.completed(self, motor, gas)

        motor, gas = self.operator.wait(self, 1, self.positioned)
        self.gas_action('prepare', list(IDS), gas)
        motor, gas = self.wait('BUILD_FOUR', self.four_ready, self.plan.settle_timeout+4)
        self.operator.completed(self, motor, gas)

        for number,(leg,sid,_) in enumerate(self.legs):
            self.leg_index,self.swing_id=number,sid
            front_left_only=self.requested_steps==1 and leg==0
            step=2+(3 if self.no_body else 4)*number
            if not self.no_body:
                motor,gas=self.operator.wait(self,step,self.ready_for_body)
                self.advance(self.body_gate,motor,gas)
                motor,gas=self.wait('BODY_SHIFT',self.body_settled,self.plan.settle_timeout+10)
                self.operator.completed(self,motor,gas)
                step+=1

            motor,gas=self.operator.wait(self,step,self.ready_for_body if self.no_body else self.body_settled)
            self.gas_action('release',[sid],gas)
            phase='VENT_FL' if front_left_only else 'VENT_LEG'
            motor,gas=self.wait(phase,self.swing_permitted,self.plan.settle_timeout+4)
            self.operator.completed(self,motor,gas)

            motor,gas=self.operator.wait(self,step+1,self.swing_permitted)
            self.landing_pose=self.landing_since=None
            self.advance(self.lift_gate,motor,gas)
            phase='SWING_FL' if front_left_only else 'SWING_LEG'
            motor,gas=self.wait(phase,self.landed,self.plan.settle_timeout+10)
            self.operator.completed(self,motor,gas)

            motor,gas=self.operator.wait(self,step+2,self.attach_allowed)
            self.gas_action('attach',[sid],gas)
            phase='REATTACH_FL' if front_left_only else 'REATTACH_LEG'
            motor,gas=self.wait(phase,self.reattached,self.plan.settle_timeout+4)
            self.operator.completed(self,motor,gas)
        self.operator.finished(self, motor, gas)


class ManualOneLeg(ManualStaged):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        require(self.requested_steps==1,'ManualOneLeg仅接受一腿参考')


def request_advance(state, directory=None):
    require(state.get('active') and state.get('mode') in MANUAL_MODES, '当前没有活动的人工联合任务')
    current = state.get('manual', {})
    require(current.get('state') == 'WAIT_OPERATOR' and current.get('ready') and current.get('offer'),
            '当前尚未开放Enter；请求未发送')
    request = dict(action='advance', job=state['job'], step=current['step'], offer=current['offer'],
                   request_id=uuid.uuid4().hex, sent_at=time.monotonic())
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
        channel.settimeout(1.0)
        channel.bind('\0im6014-enter-'+uuid.uuid4().hex)
        try:
            channel.connect(str(operator_socket(directory or run_dir(), state['job'])))
        except OSError as error:
            raise RuntimeError('人工会话接口不可用，未发送Enter；请查看combined status：'+str(error)) from error
        try:
            channel.send(json.dumps(request).encode())
            reply = json.loads(channel.recv(4096).decode())
        except (OSError, ValueError) as error:
            raise RuntimeError('Enter结果未确认，未自动重发；请查看combined status：'+str(error)) from error
    require(reply.get('job') == state['job'] and reply.get('request_id') == request['request_id'], 'Enter回包身份不符，未重发')
    return reply
