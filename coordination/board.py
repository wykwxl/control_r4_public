# 功能与用途：适配现有电机与吸盘后台并验证单足缓存、会话和许可，供联合状态机调用。
"""Board-side adapters for the existing Unix IPC and verified one-leg cache."""
import hashlib
from dataclasses import dataclass, replace
import json
import socket
import time
import uuid
from pathlib import Path

from controllers.r5 import service as motor
from embedded_sim.r5.R5_1 import staged_adapter
from scripts.r5_stage_control import require_stage as require_motor_stage
from suction_app import manual
from suction_app.manual_config import IDS, PROJECT, load_settings
from suction_app.stage_cli import require_stage as require_gas_stage
from suction_app.stage_control import load_policy

from .sequence import IDS, STAGED_LEG_ORDER, Plan, feedback, finite, initial, motor_health, require


READ_TIMEOUT = .25
ACTUATION_TIMEOUT = 2.0
TESTED_POLICY_SHA = '75abb5ee39218c4aaad9730c53180fc8abf3e41649a3e3c49481bcff3c14f79a'


@dataclass(frozen=True)
class StagedPlan(Plan):
    steps: int = 1
    lift70: bool = False
    lift_joint_peaks_deg: tuple = ()
    left_rear: bool = False


@dataclass(frozen=True)
class SingleSwingPlan(StagedPlan):
    profile: str = 'r5_single_swing'
    motor_parameter_profile: str = 'P003'


def require_single_swing_motor(motor_state):
    require(type(motor_state.get('r5_single_swing_revision')) is int and
            motor_state['r5_single_swing_revision'] >= 1,
            '电机后台缺少70°随腿推进接口，请在维护窗口构建R5并重新启动回零')
    require(motor_state.get('r5_single_swing_config_ready') is True,
            '随腿推进P003任务要求兼容的P002/P003基准、20N·m预算、100Hz和J10试验off')


def load_single_swing_plan():
    from embedded_sim.r5.single_swing import adapter
    path = adapter.prepared(4, generate=False)
    meta = json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
    require(meta.get('profile') == 'r5_single_swing' and meta.get('r5_single_swing_revision') == 1 and
            meta.get('motor_parameter_profile') == 'P003' and
            meta.get('all_support_body_advance') is False and meta.get('body_advance_during_swing') is True,
            '随腿推进缓存的来源、分段或P003参数身份异常')
    expected = [('ready_for_swing', -1), ('landed_before_swing', 0),
                ('landed_before_swing', 3), ('landed_before_swing', 1), ('complete', -1)]
    gates = meta['boundaries']
    require([(gate['kind'], gate['leg']) for gate in gates] == expected and
            type(meta.get('single_leg_swings')) is int and meta['single_leg_swings'] == 4,
            '随腿推进须为固定四腿、五个等待点')
    indices = tuple(gate['after_index'] for gate in gates)
    require(all(type(index) is int for index in indices) and 0 < indices[0] and
            all(a < b for a, b in zip(indices, indices[1:])) and indices[-1] == meta['rows']-1,
            '随腿推进等待点索引异常')
    peaks = tuple(meta['lift_joint_peaks_deg'])
    require(len(peaks) == 4 and all(finite(value) and 68.99 <= value <= 69.500001 for value in peaks),
            '随腿推进70°参考峰值异常')
    limits, config_sha = motor_plan_limits()
    return SingleSwingPlan(str(path), meta['csv_sha256'], indices, meta['rows'], *limits,
                           meta['geometry_details'], config_sha, steps=4, lift70=True,
                           lift_joint_peaks_deg=peaks)


def load_plan(steps=1, *, lift70=False):
    require(type(steps) is int and steps in (1,4), '联合分段参考只接受1腿或4腿')
    path = staged_adapter.prepared(steps, generate=False, lift70=lift70)
    order = STAGED_LEG_ORDER[:steps]
    meta = json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
    require(meta.get('lift_profile') == ('lift70' if lift70 else None), '单足缓存的抬腿档位与请求不符')
    peaks = tuple(meta['lift_joint_peaks_deg']) if lift70 else ()
    require(not lift70 or len(peaks) == steps and all(finite(value) for value in peaks), '70°档缺少摆腿峰值记录')
    gates = meta['boundaries']
    expected = [('ready_for_body', -1)]
    for number,leg in enumerate(order):
        expected += [('body_done_before_lift',leg),
                     ('complete',-1) if number+1==steps else ('landed_before_body',leg)]
    require([(gate['kind'],gate['leg']) for gate in gates] == expected and
            type(meta.get('single_leg_swings')) is int and meta['single_leg_swings'] == steps,
            '分段轨迹的等待点、腿序或次数异常')
    indices = tuple(gas['after_index'] for gas in gates)
    require(0 < indices[0] and all(a<b for a,b in zip(indices,indices[1:])) and
            indices[-1] == meta['rows']-1, '等待点索引异常')
    limits, config_sha = motor_plan_limits()
    return StagedPlan(str(path), meta['csv_sha256'], indices, meta['rows'], *limits, meta['geometry_details'],
                      config_sha, steps=steps, lift70=lift70, lift_joint_peaks_deg=peaks)


def motor_plan_limits():
    config_data = motor.CONFIG.read_bytes()
    values = dict(line.split('=',1) for line in config_data.decode('utf-8-sig').splitlines()
                  if line and not line.startswith('#') and '=' in line)
    limits = tuple(float(values[name]) for name in
                   ('support_gate_dwell_s', 'support_gate_error_deg', 'support_gate_speed_deg_s', 'support_gate_timeout_s'))
    require(all(finite(value) and value > 0 for value in limits), '电机承重门配置异常')
    return limits, hashlib.sha256(config_data).hexdigest()


class Board:
    def __init__(self, settings, policy, motor_address=None):
        self.settings, self.policy = settings, policy
        self.endpoint = motor.SOCKET if motor_address is None else motor_address
        self.channel = None

    @classmethod
    def installed(cls):
        policy = load_policy()
        require(policy.sha256 == TESTED_POLICY_SHA, '吸盘分段参数与当前联合控制版本不同')
        return cls(load_settings(), policy)

    def __enter__(self):
        # A connected socket pins the native service instance. A restart
        # cannot redirect an already checked command to its replacement.
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            sock.settimeout(READ_TIMEOUT)
            sock.bind('\0im6014-coord-'+uuid.uuid4().hex)
            sock.connect(self.endpoint)
        except OSError as error:
            sock.close()
            raise OSError(error.errno, '连接R5电机后台 '+str(error), self.endpoint) from error
        except BaseException:
            sock.close()
            raise
        self.channel = sock
        return self

    def __exit__(self, *exc):
        if self.channel:
            self.channel.close()
        self.channel = None

    def _motor_rpc(self, command):
        require(self.channel is not None, '电机IPC未连接')
        data = command.encode()
        require(len(data) <= 256, '电机命令超过现有IPC长度')
        try:
            self.channel.send(data)
            packet, _, flags, _ = self.channel.recvmsg(32768)
            require(not (flags & socket.MSG_TRUNC), '电机回包过长')
            reply = packet.decode()
        except (OSError, ValueError) as error:
            # Never use a late reply to acknowledge a subsequent command.
            self.__exit__()
            raise RuntimeError(f'电机IPC {command.split()[0]} ({self.endpoint}): {error}') from error
        require(reply.startswith('OK'), '电机拒绝请求 '+reply[:400])
        return reply

    def motor_status(self):
        reply = self._motor_rpc('status')
        require(reply.startswith('OK\n'), '电机状态回包格式异常')
        state = json.loads(reply[3:])
        require_motor_stage(motor, state)
        return state

    def motor_action(self, command):
        return self._motor_rpc(command)

    def _gas_rpc(self, request, timeout):
        result = manual.exchange(request, timeout=timeout)
        gas = result['status']
        require_gas_stage(gas)
        require(gas['config_sha256'] == self.settings.sha256 and gas['stage']['policy_sha256'] == self.policy.sha256,
                '板端文件与常驻吸盘后台的配置身份不同')
        return result

    def gas_status(self):
        return self._gas_rpc(dict(action='status', request_id=uuid.uuid4().hex), READ_TIMEOUT)['status']

    def gas_action(self, command, ids, gas, request_id):
        stage = gas['stage']
        req = dict(action='suction_stage', request_id=request_id, ids=ids,
                   config=str(self.settings.path), config_sha256=self.settings.sha256, project_root=str(PROJECT),
                   stage_command=command, stage_session=stage['session'], stage_run=stage['run'],
                   stage_state_revision=stage['state_revision'], stage_policy_sha256=self.policy.sha256)
        return self._gas_rpc(req, ACTUATION_TIMEOUT)

    def preflight(self, checkpoint=lambda: None):
        # Observe distinct fresh samples on each cup and exercise both live
        # IPC endpoints. Startup no longer requires near-zero pressure.
        deadline = time.monotonic()+3
        first = anchor = None
        while True:
            checkpoint()
            motor_state, gas = self.motor_status(), self.gas_status()
            current = initial(motor_state, gas, time.monotonic(), self.policy.values)
            stamps = [gas['pressures'][str(sid)]['sample_at'] for sid in IDS]
            if anchor is None:
                anchor, first = current, stamps
            require(anchor == current, '预检期间后台会话或控制权改变')
            if all(new-old >= self.policy['release_stable_seconds'] for new, old in zip(stamps, first)):
                return anchor, motor_state, gas
            require(time.monotonic() < deadline, '预检等待四杯新的有效采样超时')
            time.sleep(.08)


def pin_reference(plan, directory):
    payload = Path(plan.path).read_bytes()
    require(hashlib.sha256(payload).hexdigest() == plan.sha,
            '起步前轨迹文件身份改变')
    require(hashlib.sha256(motor.CONFIG.read_bytes()).hexdigest() == plan.motor_config_sha,
            '起步前板端电机配置文件身份改变')
    # The native backend opens the CSV asynchronously. Keep those exact
    # bytes outside the directory the operator uploads, once per digest.
    profile = getattr(plan, 'profile', '')
    prefix = ('single-swing' if profile == 'r5_single_swing'
              else 'biped' if profile == 'r5_biped' else 'one')
    reference = directory/f'{prefix}-{plan.sha}.csv'
    if reference.exists():
        require(not reference.is_symlink() and hashlib.sha256(reference.read_bytes()).hexdigest() == plan.sha,
                '联合轨迹副本校验失败')
    else:
        temp = directory/('ref-'+uuid.uuid4().hex+'.tmp')
        try:
            with temp.open('xb') as stream:
                stream.write(payload)
            temp.chmod(0o400)
            temp.replace(reference)
        finally:
            temp.unlink(missing_ok=True)
    return replace(plan,path=str(reference))


def freeze_owned_motor(anchor, board_factory=None):
    """One best-effort hold on the exact native session/run, using a fresh peer."""
    try:
        # Holding the motor must work even if the suction files or IPC have failed.
        with (board_factory() if board_factory else Board(None, None)) as board:
            motor_state = board.motor_status()
            if motor_state['stage_session'] == anchor['motor_session'] and motor_state['stage_run'] == anchor['motor_run']-1 and motor_state['state'] == 'WAIT':
                return True, '已核实电机仍在原WAIT'
            if (motor_state['stage_session'], motor_state['stage_run']) != (anchor['motor_session'], anchor['motor_run']):
                return False, '非本任务电机会话或run，旧任务保持未确认'
            if motor_state['fault_hold']:
                return True, '已核实电机 FAULT_HOLD，可通信通道受控'
            if motor_state['state'] == 'CURRENT_HOLD':
                return True, '已核实电机 CURRENT_HOLD'
            final_pair = (anchor.get('coordination_profile') in ('r5_biped', 'r5_single_swing') and
                          motor_state.get('stage_profile') == anchor['coordination_profile'] and
                          motor_state.get('stage_kind') == 'complete' and motor_state['state'] in ('STAGE_WAIT', 'STAGE_BLOCKED'))
            if not motor_state['stage_active'] and motor_state['state'] != 'STAGE_COMPLETE' and not final_pair:
                return False, '原任务已退出，当前电机状态 '+motor_state['state']
            board.motor_action('hold')
            observed = board.motor_status()
            require((observed['stage_session'], observed['stage_run']) == (anchor['motor_session'], anchor['motor_run']) and
                    observed['state'] in ('CURRENT_HOLD','FAULT_HOLD'), '保持回读状态异常')
            return True, '已核实电机 '+observed['state']
    except Exception as error:
        return False, '电机保持未确认，请现场核对 '+str(error)


def retire_suction(anchor, own_requests, board_factory=None):
    """Cancel the owned suction run using its current revision and zero output writes."""
    if not own_requests:
        return True, '本任务尚未请求吸盘动作'
    try:
        board = board_factory() if board_factory else Board.installed()
        gas = board.gas_status()
        stage = gas['stage']
        if (stage['session'], stage['run']) != (anchor['suction_session'], anchor['suction_run']) or not stage['active']:
            return True, '本次吸盘许可已失效'
        accepted = stage['command_seq']-anchor['suction_seq']
        # An intent is journaled before it is sent. On a rejected/lost last
        # request the previous, positively identified run can still be retired.
        if (not 0 < accepted <= len(own_requests) or
                any(cup['request_id'] not in own_requests[:accepted] for cup in stage['cups'].values())):
            return False, '吸盘动作归属待现场核对，保留输出'
        reply = board.gas_action('cancel', [], gas, uuid.uuid4().hex)
        require(reply['result']['output_writes'] == 0 and not reply['status']['stage']['active'],
                '吸盘许可撤销回读异常')
        return True, '吸盘分段许可已撤销，泵阀保留当前输出'
    except Exception as error:
        return False, '吸盘许可撤销未确认，请现场核对 '+str(error)


def check_body_hold(anchor, board_factory=None):
    """Read actual final hold and four continuing pumps after retiring permits."""
    with (board_factory() if board_factory else Board.installed()) as board:
        motor_state, gas = board.motor_status(), board.gas_status()
        motor_health(motor_state)
        require((motor_state['stage_session'], motor_state['stage_run']) ==
                (anchor['motor_session'], anchor['motor_run']) and motor_state['state'] == 'CURRENT_HOLD' and
                motor_state['stage_cancelled'] is True and motor_state['stage_active'] is False,
                '推身试验结束保持或电机任务归属未确认')
        feedback(gas, time.monotonic(), board.policy.values)
        stage = gas['stage']
        require((stage['session'], stage['run'], stage['command_seq'], gas['config_sha256'], stage['policy_sha256']) ==
                (anchor['suction_session'], anchor['suction_run'], anchor['suction_seq']+2,
                 anchor['suction_config'], anchor['suction_policy']) and
                stage['active'] is False and stage['cancelled'] is True,
                '推身试验结束吸盘任务归属或许可撤销未确认')
        require(gas['coils'] == [True]*4+[False]*4, '推身试验结束四脚持续抽气未确认')
        if board.policy['attach_hold_pressure_check_enabled']:
            require(all(gas['pressures'][str(sid)]['pressure_kpa'] <= board.policy['attach_revoke_kpa'] for sid in IDS),
                    '推身试验结束四脚保持压力未确认')
        return motor_state, gas
