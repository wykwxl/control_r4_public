# 功能与用途：实现单足吸盘准备、排气和重抽许可状态机，复用原泵阀与压力逻辑。
"""Stage-2 suction controller. Never imports or commands the motor controller."""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import time
import uuid

from .manual_config import FEET, IDS, SUCTION
from .protocol import SensorError

STAGE_REVISION = 1
POLICY_PATH = SUCTION/'config/stage_control.json'
EPS = 1e-9


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def release_pressure_ok(pressure, policy, *, holding=False):
    """Pressure criterion only; time, samples and relay checks remain separate."""
    # A holding check may only preserve an already confirmed release permit.
    # Callers still require cup.ready and valid/fresh feedback and outputs.
    if holding and not policy['release_hold_pressure_check_enabled']:
        return finite(pressure)
    tolerance = policy['release_revoke_tolerance_kpa' if holding else 'release_zero_tolerance_kpa']
    return (finite(pressure) and pressure >= -tolerance and
            (policy['release_positive_pressure_allowed'] or pressure <= tolerance))


@dataclass(frozen=True)
class StagePolicy:
    path: Path
    sha256: str
    values: dict

    def __getitem__(self, key):
        return self.values[key]


def load_policy(path=POLICY_PATH):
    try:
        payload = Path(path).read_bytes()
        data = json.loads(payload.decode('utf-8-sig'))
        expected = {'schema', 'attach_threshold_kpa', 'attach_revoke_kpa', 'attach_hold_pressure_check_enabled', 'attach_expected_seconds',
                    'attach_stable_seconds', 'attach_timeout_seconds', 'release_min_seconds',
                    'release_expected_seconds', 'release_positive_pressure_allowed', 'release_hold_pressure_check_enabled',
                    'release_zero_tolerance_kpa', 'release_revoke_tolerance_kpa',
                    'release_stable_seconds', 'release_timeout_seconds', 'minimum_samples',
                    'pressure_max_age_seconds', 'sample_max_gap_seconds', 'relay_max_age_seconds'}
        if not isinstance(data, dict) or set(data) != expected or type(data['schema']) is not int or data['schema'] != 1:
            raise ValueError('schema或参数键不符')
        if type(data['minimum_samples']) is not int or not 2 <= data['minimum_samples'] <= 20:
            raise ValueError('minimum_samples须为2～20')
        flags = {'attach_hold_pressure_check_enabled', 'release_positive_pressure_allowed', 'release_hold_pressure_check_enabled'}
        for key in flags:
            if type(data[key]) is not bool:
                raise ValueError(key+'须为布尔值')
        numeric = expected-{'schema', 'minimum_samples'}-flags
        if any(not finite(data[key]) for key in numeric):
            raise ValueError('参数须为有限数，不能为布尔值')
        if not -101 <= data['attach_threshold_kpa'] <= data['attach_revoke_kpa'] < 0:
            raise ValueError('吸附须使用负表压，撤销阈值应高于进入阈值')
        if not 0 < data['release_zero_tolerance_kpa'] <= data['release_revoke_tolerance_kpa'] <= 5:
            raise ValueError('近零范围或迟滞范围无效')
        for key in numeric-{'attach_threshold_kpa', 'attach_revoke_kpa', 'release_zero_tolerance_kpa', 'release_revoke_tolerance_kpa'}:
            if not 0 < data[key] <= 60:
                raise ValueError(key+'须为0～60秒内的正数')
        if (data['attach_timeout_seconds'] <= max(data['attach_expected_seconds'], data['attach_stable_seconds']) or
                data['release_timeout_seconds'] <= max(data['release_min_seconds'], data['release_expected_seconds'],
                                                       data['release_stable_seconds'])):
            raise ValueError('超时须大于正常参考/最低持续/稳定时间')
        return StagePolicy(Path(path).resolve(), hashlib.sha256(payload).hexdigest(), data)
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise SensorError('吸盘分段参数无效：'+str(error)) from error


class CupReadiness:
    def __init__(self, sid, mode='unknown', confirmed_at=None, requested_at=None, request_id=None,
                 initial_pressure=None, output_changed=False):
        self.sid, self.mode, self.confirmed_at = sid, mode, confirmed_at
        self.requested_at, self.request_id = requested_at, request_id
        self.initial_pressure, self.output_changed = initial_pressure, output_changed
        self.ready = self.ever_ready = False
        self.phase = 'inactive'
        self.reason = '尚未建立本次动作的确认记录'
        self.last_seen = confirmed_at
        self.stable_from = self.first_qualified_at = self.first_threshold_at = None
        self.samples, self.stable_s = 0, 0.
        self.pressure = self.sample_at = None

    def revoke(self, phase, reason):
        self.ready, self.phase, self.reason = False, phase, reason
        self.stable_from, self.samples, self.stable_s = None, 0, 0.

    def observe(self, now, reading, policy, relay_ok, pressure_error):
        if self.mode == 'unknown':
            return
        reading = reading if isinstance(reading, dict) else {}
        stamp, pressure = reading.get('sample_at'), reading.get('pressure_kpa')
        self.pressure = pressure if finite(pressure) else None
        self.sample_at = stamp if finite(stamp) else None
        valid = (not pressure_error and reading.get('valid') is True and reading.get('fresh') is True and
                 finite(stamp) and finite(pressure) and -101 <= pressure <= 101 and
                 -EPS <= now-stamp <= policy['pressure_max_age_seconds']+EPS)
        is_new = finite(stamp) and (self.last_seen is None or stamp > self.last_seen+EPS)
        gap = None if not is_new or self.last_seen is None else stamp-self.last_seen
        if is_new:
            self.last_seen = stamp
        if not relay_ok or not valid:
            self.revoke('unavailable', '继电器读回无效/陈旧' if not relay_ok else '压力无效/陈旧')
            return
        if stamp <= self.confirmed_at+EPS:
            self.revoke('waiting_sample', '等待本次输出确认后的新压力采样')
            return
        if not is_new:
            return  # A cached sample can never advance any confirmation timer.
        if gap is not None and gap > policy['sample_max_gap_seconds']+EPS:
            self.revoke('confirming', '采样间隔过长，重新确认')
        if self.ready:
            # Once this output request has qualified, a pressure excursion alone
            # no longer retires its permit when its numeric guard is disabled.
            # Invalid/stale samples and relay failures are still handled above.
            retained = ((not policy['attach_hold_pressure_check_enabled'] or pressure <= policy['attach_revoke_kpa']) if self.mode == 'pump' else
                        release_pressure_ok(pressure, policy, holding=True))
            if retained:
                return
            self.revoke('waiting_pressure', '压力离开保持范围，已撤销就绪')
        qualified = (pressure <= policy['attach_threshold_kpa'] if self.mode == 'pump' else
                     release_pressure_ok(pressure, policy))
        if not qualified:
            release_reason = '等待残余负压解除' if policy['release_positive_pressure_allowed'] else '等待近零压'
            self.revoke('waiting_pressure', '等待负压达标' if self.mode == 'pump' else release_reason)
            return
        if self.first_threshold_at is None:
            self.first_threshold_at = stamp
        if self.stable_from is None:
            self.stable_from = stamp
        self.samples += 1
        self.stable_s = stamp-self.stable_from
        stable = (self.samples >= policy['minimum_samples'] and
                  self.stable_s+EPS >= policy['attach_stable_seconds' if self.mode == 'pump' else 'release_stable_seconds'])
        minimum = 0. if self.mode == 'pump' else policy['release_min_seconds']
        if not stable:
            self.phase, self.reason = 'confirming', '连续新采样确认中'
        elif stamp-self.confirmed_at+EPS < minimum:
            self.phase, self.reason = 'waiting_min_time', '排气压力已确认，等待最低排气时长及新采样'
        else:
            self.ready = self.ever_ready = True
            self.phase, self.reason = ('attached' if self.mode == 'pump' else 'released'), None
            if self.first_qualified_at is None:
                self.first_qualified_at = stamp

    def snapshot(self, now):
        elapsed = None if self.confirmed_at is None else max(0., now-self.confirmed_at)
        return dict(sensor_id=self.sid, foot=FEET[self.sid], mode=self.mode, phase=self.phase,
                    ready=self.ready, reason=self.reason, pressure_kpa=self.pressure, sample_at=self.sample_at,
                    request_id=self.request_id, command_requested_at=self.requested_at,
                    outputs_confirmed_at=self.confirmed_at, elapsed_s=elapsed, valid_samples=self.samples,
                    stable_s=self.stable_s, first_qualified_at=self.first_qualified_at,
                    first_threshold_at=self.first_threshold_at,
                    confirmed_to_threshold_s=None if self.first_threshold_at is None else self.first_threshold_at-self.confirmed_at,
                    confirmed_to_ready_s=None if self.first_qualified_at is None else self.first_qualified_at-self.confirmed_at,
                    initial_pressure_kpa=self.initial_pressure, output_changed=self.output_changed,
                    mechanical_detachment_measured=False)


class SuctionStageController:
    def __init__(self, engine, policy, clock=time.monotonic, session=None):
        self.engine, self.policy, self.clock = engine, policy, clock
        self.session = session or uuid.uuid4().hex
        self.run = self.revision = 0
        self.command_seq = 0
        self.active = self.cancelled = False
        self.fault = self.cancel_reason = None
        self.release_id = None
        self.cups = {sid: CupReadiness(sid) for sid in IDS}
        self._signature = None

    def _fault(self, reason):
        self.fault = reason
        for cup in self.cups.values():
            cup.revoke('fault', reason)

    def invalidate(self, reason):
        """Legacy/manual takeover cancels permissions, without touching outputs."""
        if self.active:
            self.active, self.cancelled, self.cancel_reason = False, True, reason
            self.release_id = None
            self.cups = {sid: CupReadiness(sid) for sid in IDS}
            self.revision += 1

    def snapshot(self, pressures, pressure_error=None):
        now = self.clock()
        coils, observed = self.engine.coils, self.engine.observed_at
        relay_ok = (self.engine.error is None and isinstance(coils, (list, tuple)) and len(coils) == 8 and
                    all(type(v) is bool for v in coils) and finite(observed) and
                    -EPS <= now-observed <= self.policy['relay_max_age_seconds']+EPS)
        if self.active and self.fault is None:
            if relay_ok:
                for sid, cup in self.cups.items():
                    if cup.mode != 'unknown' and (coils[sid//4-1] != (cup.mode == 'pump') or
                                                  coils[sid//4+3] != (cup.mode == 'vent')):
                        self._fault(f'ID{sid}泵阀读回与本次动作不符；输出保持，未自动修复')
                        break
            if self.fault is None:
                for sid, cup in self.cups.items():
                    cup.observe(now, pressures.get(str(sid)), self.policy, relay_ok, pressure_error)
                    if cup.confirmed_at is not None:
                        timeout = self.policy['attach_timeout_seconds' if cup.mode == 'pump' else 'release_timeout_seconds']
                        deadline = cup.confirmed_at+timeout
                        late = cup.first_qualified_at is not None and cup.first_qualified_at > deadline+EPS
                        if late or (not cup.ever_ready and now >= deadline-EPS):
                            self._fault(f'ID{sid}{"建压" if cup.mode == "pump" else "排气"}确认超时；输出保持，不自动重试')
                            break
        body_ready = (self.active and self.fault is None and self.release_id is None and
                      all(c.mode == 'pump' and c.ready for c in self.cups.values()))
        supports_ready = (self.active and self.fault is None and self.release_id is not None and
                          all(self.cups[sid].mode == 'pump' and self.cups[sid].ready for sid in IDS if sid != self.release_id))
        swing_ready = bool(supports_ready and self.cups[self.release_id].mode == 'vent' and self.cups[self.release_id].ready)
        phase = ('cancelled' if self.cancelled else 'idle') if not self.active else (
            'fault' if self.fault else 'all_attached' if body_ready else
            'ready_for_swing' if swing_ready else 'releasing' if self.release_id is not None else 'building')
        signature = (self.active, self.run, self.cancelled, self.fault, self.release_id, phase,
                     tuple((c.mode, c.phase, c.ready, c.reason) for c in self.cups.values()))
        if signature != self._signature:
            self.revision += 1
            self._signature = signature
        cups = {}
        for sid, cup in self.cups.items():
            expected = self.policy['release_expected_seconds' if cup.mode == 'vent' else 'attach_expected_seconds']
            cups[str(sid)] = dict(cup.snapshot(now), expected_seconds=expected,
                                  predicted_pressure_at=None if cup.confirmed_at is None else cup.confirmed_at+expected,
                                  prediction_is_permission=False,
                                  timing_basis='final_output_readback_to_qualifying_pressure_sample')
        return dict(available=True, revision=STAGE_REVISION, session=self.session, run=self.run, state_revision=self.revision,
                    command_seq=self.command_seq,
                    active=self.active, cancelled=self.cancelled, cancel_reason=self.cancel_reason,
                    phase=phase, fault=self.fault, release_id=self.release_id, body_ready=bool(body_ready),
                    supports_ready=bool(supports_ready), swing_ready=swing_ready,
                    readiness_source='suction_feedback_only', motor_control=False, motor_phase_verified=False,
                    policy_path=str(self.policy.path), policy_sha256=self.policy.sha256,
                    parameters=dict(self.policy.values), cups=cups,
                    monotonic_s=now, wall_time_ns=time.time_ns(), outputs_held_until_explicit_command=True)

    def command(self, request, pressures, pressure_error=lambda: None):
        """One transaction per matching current session/run/state revision; never retries."""
        current = self.snapshot(pressures(), pressure_error())
        if type(request.get('request_id')) is not str or not 1 <= len(request['request_id']) <= 128:
            raise SensorError('吸盘分段须提供有效request_id；未发动作')
        if (request.get('stage_session') != self.session or type(request.get('stage_run')) is not int or
                request['stage_run'] != self.run or type(request.get('stage_state_revision')) is not int or
                request['stage_state_revision'] != self.revision or request.get('stage_policy_sha256') != self.policy.sha256):
            raise SensorError('吸盘分段请求已过期或参数/会话不符；未发动作，先status核对')
        command, ids = request.get('stage_command'), request.get('ids')
        valid_ids = (isinstance(ids, list) and all(type(sid) is int and sid in IDS for sid in ids) and
                     len(ids) == len(set(ids)))
        if not valid_ids:
            raise SensorError('吸盘分段ID列表无效；未发动作')
        if command == 'cancel':
            if ids:
                raise SensorError('cancel不接受ID')
            self.command_seq += 1
            self.invalidate('明确取消吸盘分段任务')
            self.cancelled, self.cancel_reason = True, '明确取消吸盘分段任务'
            self.revision += 1
            return dict(action='suction_stage', stage_command=command, output_writes=0)
        if command == 'prepare':
            if ids != list(IDS) or self.active:
                raise SensorError('prepare须选择四脚且当前无活动任务；需重建时先明确stage cancel')
        elif command in ('attach', 'release'):
            if not self.active or self.fault:
                raise SensorError('吸盘分段未活动或已故障；先status处理，不自动恢复')
            if not ids or (command == 'release' and (len(ids) != 1 or not current['body_ready'])):
                raise SensorError('release须四脚吸附均就绪且选择单脚；先恢复当前脚并等待，不发动作')
        else:
            raise SensorError('未知吸盘分段命令；未发动作')
        initial = pressures()
        requested_at = self.clock()
        self.command_seq += 1
        self.revision += 1  # Consume this request before the first possible write.
        if command == 'prepare':
            self.run += 1
            self.active, self.cancelled, self.cancel_reason, self.fault = True, False, None, None
            self.release_id = None
        action = 'vent' if command == 'release' else 'pump'

        def guard(channel, enabled):
            if command != 'release' or not enabled or channel != ids[0]//4+4:
                return
            # Recheck other supports immediately before opening the valve,
            # after any slow relay reads/writes. Never wait here for pressure.
            actual = self.engine.refresh()
            latest, now = pressures(), self.clock()
            for sid in IDS:
                if sid == ids[0]:
                    continue
                cup = self.cups[sid]
                cup.observe(now, latest.get(str(sid)), self.policy, True, pressure_error())
                if not cup.ready or not actual[sid//4-1] or actual[sid//4+3]:
                    raise SensorError(f'开排气阀前ID{sid}支撑已未确认；未开阀，先status核对')
        try:
            result = self.engine.execute(action, ids, before_write=guard if command == 'release' else None)
            confirmed_at = self.engine.observed_at
            if not finite(confirmed_at):
                raise SensorError('输出确认缺少有效时间戳')
            for sid in ids:
                reading = initial.get(str(sid), {})
                p = reading.get('pressure_kpa') if reading.get('valid') and reading.get('fresh') and finite(reading.get('pressure_kpa')) else None
                changed = any(w['channel'] in (sid//4, sid//4+4) for w in result['confirmed_writes'])
                self.cups[sid] = CupReadiness(sid, action, confirmed_at, requested_at,
                                              request.get('request_id'), p, changed)
            if command == 'release':
                self.release_id = ids[0]
            elif self.release_id in ids:
                self.release_id = None
        except (SensorError, OSError) as error:
            self._fault('泵阀动作未确认：'+str(error))
            self.revision += 1
            raise
        self.snapshot(pressures(), pressure_error())
        return dict(result, action='suction_stage', stage_command=command, stage_run=self.run,
                    command_requested_at=requested_at, outputs_confirmed_at=confirmed_at,
                    command_confirmation_s=confirmed_at-requested_at)
