# 功能与用途：适配双足电机分段与双杯吸盘协议，复用既有后台并核对分组缓存和许可身份。
"""Double-leg adapters to the same native motor and suction service owners."""
from dataclasses import dataclass
import hashlib
import json
import time
from pathlib import Path

from embedded_sim.r5.biped import g2_cache, staged_adapter
from scripts.r5_biped_control import require_stage as require_motor_biped
from suction_app.biped_stage_control import BIPED_STAGE_REVISION, GROUPS
from suction_app.manual_config import PROJECT, load_settings
from suction_app.stage_control import load_policy

from .board import ACTUATION_TIMEOUT, READ_TIMEOUT, TESTED_POLICY_SHA, Board, manual, motor
from .sequence import Plan, initial, finite, require


@dataclass(frozen=True)
class BipedPlan(Plan):
    cycles: int = 2
    profile: str = 'r5_biped'
    budgets: tuple = ()
    headroom_fraction: float = .15
    lift_deg: int = staged_adapter.DEFAULT_LIFT_DEG
    swing_deg: int = staged_adapter.DEFAULT_SWING_DEG
    timing: str = None

    def phase_at(self, index):
        return g2_cache.phase_at(index) if self.timing else staged_adapter.phase_at(index)

    def require_motor_timing(self, state):
        require(not self.timing or state.get('biped_stage_revision', 0) >= g2_cache.REVISION,
                '电机后台尚未加载新版G2轨迹校验；请在维护窗口重编并重新启动R5服务')


def biped_initial(motor_state, gas, now, policy):
    require(gas.get('other_stage_active') is False, '单足吸盘分段仍活动，双足不接管')
    require(gas['stage'].get('profile') == 'r5_biped', '吸盘回复并非双足接口')
    return dict(initial(motor_state, gas, now, policy), coordination_profile='r5_biped')


def load_plan(cycles=2, *, lift_deg=None, swing_deg=None, timing=None):
    lift, swing = g2_cache.angles(lift_deg, swing_deg, timing)
    path = g2_cache.prepared(cycles, lift_deg=lift, swing_deg=swing, timing=timing)
    meta = json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
    require(meta.get('j2_lift_deg') == lift and meta.get('j1_swing_deg') == swing,
            '双足缓存的J2抬腿或J1摆动幅值与所选档位不符')
    gates = meta['boundaries']
    indices = tuple(g['after_index'] for g in gates)
    half = g2_cache.HALF if timing else staged_adapter.HALF
    require(len(indices) == 2*cycles+1 and indices[0] == 299 and indices[-1] == meta['rows']-1 and
            all(b-a == half for a, b in zip(indices, indices[1:])), '双足缓存等待点与完整组样本不符')
    raw = motor.CONFIG.read_bytes()
    values = dict(line.split('=', 1) for line in raw.decode('utf-8-sig').splitlines() if line and not line.startswith('#') and '=' in line)
    limits = tuple(float(values[name]) for name in ('support_gate_dwell_s', 'support_gate_error_deg',
                                                   'support_gate_speed_deg_s', 'support_gate_timeout_s'))
    budgets = tuple(map(float, values['torque_budget_nm'].split(',')))
    fraction = float(values.get('support_gate_headroom_fraction', '.15'))
    require(all(finite(v) and v > 0 for v in limits+budgets) and len(budgets) == 16 and 0 < fraction < 1,
            '双足运行的电机停稳/力矩预算配置异常')
    geometry = dict(reference='frozen_joint_reference', contact_measured=False, bearing_measured=False)
    return BipedPlan(str(path), meta['csv_sha256'], indices, meta['rows'], *limits, geometry,
                     hashlib.sha256(raw).hexdigest(), cycles=cycles, budgets=budgets, headroom_fraction=fraction,
                     lift_deg=lift, swing_deg=swing, timing=timing)


class BipedBoard(Board):
    @classmethod
    def installed(cls):
        policy = load_policy()
        require(policy.sha256 == TESTED_POLICY_SHA, '双足沿用当前已确认的吸盘policy；配置身份不符')
        return cls(load_settings(), policy)

    def motor_status(self):
        reply = self._motor_rpc('status')
        require(reply.startswith('OK\n'), '双足电机状态回包异常')
        state = json.loads(reply[3:])
        require_motor_biped(motor, state)
        return state

    def _gas_rpc(self, request, timeout):
        reply = manual.exchange(request, timeout=timeout)
        raw = reply['status']
        stage = raw.get('biped_stage', {})
        require(raw.get('biped_stage_control_revision', 0) >= BIPED_STAGE_REVISION and
                stage.get('available') is True and stage.get('profile') == 'r5_biped',
                '吸盘后台未加载双足分段接口；需维护窗口显式更新并重启吸盘服务')
        require(raw['config_sha256'] == self.settings.sha256 and stage['policy_sha256'] == self.policy.sha256,
                '双足吸盘后台与本地配置/policy身份不同')
        gas = dict(raw, stage=stage, other_stage_active=bool(raw.get('stage', {}).get('active')))
        return dict(reply, status=gas)

    def gas_action(self, command, ids, gas, request_id):
        group = next((name for name, cups in GROUPS.items() if ids == list(cups)), None)
        if command in ('prepare', 'cancel'):
            group = None
        stage = gas['stage']
        request = dict(action='suction_biped_stage', request_id=request_id, ids=ids, group=group,
                       config=str(self.settings.path), config_sha256=self.settings.sha256, project_root=str(PROJECT),
                       stage_command=command, stage_session=stage['session'], stage_run=stage['run'],
                       stage_state_revision=stage['state_revision'], stage_policy_sha256=self.policy.sha256)
        return self._gas_rpc(request, ACTUATION_TIMEOUT)

    def preflight(self, checkpoint=lambda: None):
        deadline, anchor, first = time.monotonic()+3, None, None
        while True:
            checkpoint()
            state, gas = self.motor_status(), self.gas_status()
            current = biped_initial(state, gas, time.monotonic(), self.policy.values)
            stamps = [gas['pressures'][str(sid)]['sample_at'] for sid in (4, 8, 12, 16)]
            if anchor is None:
                anchor, first = current, stamps
            require(anchor == current, '双足预检期间会话或所有权变化')
            if all(new-old >= self.policy['release_stable_seconds'] for new, old in zip(stamps, first)):
                return anchor, state, gas
            require(time.monotonic() < deadline, '双足预检等待四杯新采样超时')
            time.sleep(.08)
