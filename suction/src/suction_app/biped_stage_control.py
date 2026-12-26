# 功能与用途：实现双足分组吸盘事务和一次性许可，处理双杯抽排气证据、故障锁存及模式互斥。
"""Independent diagonal-pair permits over the existing suction UART owner."""
from .manual_config import IDS
from .protocol import SensorError
from .stage_control import CupReadiness, SuctionStageController, finite

BIPED_STAGE_REVISION = 1
GROUPS = {'A': (4, 8), 'B': (12, 16)}


def select_stage(action, request, single, biped):
    """One active profile; rejecting another profile never changes its outputs."""
    if action not in ('suction_stage', 'suction_biped_stage'):
        raise SensorError('未知吸盘分段接口')
    target, other = (biped, single) if action == 'suction_biped_stage' else (single, biped)
    if target is None:
        raise SensorError('吸盘分段参数不可用，请检查当前policy')
    if other is not None and other.active and request.get('stage_command') != 'cancel':
        raise SensorError('另一套单足/双足吸盘分段仍活动；本请求未接管或写输出')
    return target


class BipedSuctionStageController(SuctionStageController):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.group = self.release_group = None
        self.used_requests = set()
        self.last_transaction = None
        self.last_fault = None
        self._pair_signature = None

    def invalidate(self, reason):
        super().invalidate(reason)
        self.group = self.release_group = None

    def _fault(self, reason):
        self.last_fault = reason
        super()._fault(reason)

    def snapshot(self, pressures, pressure_error=None):
        result = super().snapshot(pressures, pressure_error)
        good = self.active and self.fault is None
        targets = GROUPS.get(self.group, ())
        support = tuple(sid for sid in IDS if sid not in targets)
        supports = bool(good and targets and all(self.cups[sid].mode == 'pump' and self.cups[sid].ready for sid in support))
        body = bool(good and self.release_group is None and all(c.mode == 'pump' and c.ready for c in self.cups.values()))
        swing = bool(supports and self.release_group == self.group and
                     all(self.cups[sid].mode == 'vent' and self.cups[sid].ready for sid in targets))
        phase = ('cancelled' if self.cancelled else 'idle') if not self.active else (
            'fault' if self.fault else 'all_attached' if body else 'ready_for_pair' if swing else
            'releasing_pair' if self.release_group else 'building')
        signature = self.group, self.release_group, body, supports, swing, phase
        if signature != self._pair_signature:
            self.revision += 1
            self._pair_signature = signature
        result.update(profile='r5_biped', revision=BIPED_STAGE_REVISION, state_revision=self.revision,
                      phase=phase, body_ready=body, supports_ready=supports, swing_ready=swing,
                      group=self.group, release_group=self.release_group,
                      release_ids=list(GROUPS.get(self.release_group, ())), support_ids=list(support) if targets else [],
                      release_id=None, last_transaction=self.last_transaction, last_fault=self.last_fault,
                      physical_contact_measured=False, physical_bearing_measured=False)
        return result

    def command(self, request, pressures, pressure_error=lambda: None):
        current = self.snapshot(pressures(), pressure_error())
        rid = request.get('request_id')
        if (not isinstance(rid, str) or not 1 <= len(rid) <= 128 or rid in self.used_requests or
                request.get('stage_session') != self.session or type(request.get('stage_run')) is not int or
                request['stage_run'] != self.run or type(request.get('stage_state_revision')) is not int or
                request['stage_state_revision'] != self.revision or request.get('stage_policy_sha256') != self.policy.sha256):
            raise SensorError('双足吸盘请求重复、过期或身份不符；未写输出')
        command, group, ids = request.get('stage_command'), request.get('group'), request.get('ids')
        if not isinstance(ids, list) or any(type(sid) is not int for sid in ids):
            raise SensorError('双足须提供明确ID列表')
        if command == 'cancel':
            if ids or group is not None:
                raise SensorError('双足cancel不接受组或ID')
            self.used_requests.add(rid)
            self.command_seq += 1
            self.invalidate('明确取消双足吸盘许可')
            self.cancelled, self.cancel_reason = True, '明确取消双足吸盘许可'
            self.fault = None  # Explicit zero-output retirement; historical reason remains in last_fault/log.
            self.cups = {sid: CupReadiness(sid) for sid in IDS}
            self.revision += 1
            return dict(action='suction_biped_stage', stage_command=command, stage_run=self.run,
                        profile='r5_biped', ids=[], group=None, output_writes=0)
        if command == 'prepare':
            if group is not None or ids != list(IDS) or self.active or self.engine.coils != [False]*8:
                raise SensorError('双足prepare需要本分段空闲、四脚ID且八路OFF；未写输出')
        elif command in ('release', 'attach'):
            if not self.active or self.fault or group not in GROUPS or ids != list(GROUPS[group]):
                raise SensorError('双足组/ID/活动状态不符；未写输出')
            if command == 'release' and not current['body_ready']:
                raise SensorError('双足排气需要四杯本次吸附均就绪')
            if command == 'attach' and (self.release_group != group or not current['swing_ready']):
                raise SensorError('双足重抽需要同组双杯已排气确认且另一组仍就绪')
        else:
            raise SensorError('未知双足吸盘动作')

        initial, requested_at = pressures(), self.clock()
        if command == 'prepare':
            self.run += 1
            self.used_requests.clear()
            self.cups = {sid: CupReadiness(sid) for sid in IDS}
            self.active, self.cancelled, self.fault, self.cancel_reason = True, False, None, None
        self.used_requests.add(rid)
        self.command_seq += 1
        self.revision += 1  # Consume identity before any output may change.
        self.group = group
        self.release_group = group if command == 'release' else None
        mode = 'vent' if command == 'release' else 'pump'
        other = tuple(sid for sid in IDS if sid not in ids)
        confirmed, writes, times = [], [], {}
        self.last_transaction = dict(request_id=rid, command=command, group=group, ids=list(ids),
                                     confirmed_ids=confirmed, cup_confirmed_at=times,
                                     confirmed_writes=writes, outputs_known=True, error=None)

        def guard(_channel, _enabled):
            if command == 'prepare':
                return
            actual, latest, now = self.engine.refresh(), pressures(), self.clock()
            for sid in other:
                cup = self.cups[sid]
                output_ok = actual[sid//4-1] is True and actual[sid//4+3] is False
                cup.observe(now, latest.get(str(sid)), self.policy, output_ok, pressure_error())
                if not output_ok or cup.mode != 'pump' or not cup.ready:
                    raise SensorError(f'双杯事务写输出前ID{sid}支撑就绪已撤销；没有继续写入')

        try:
            for sid in ids:
                result = self.engine.execute(mode, [sid], before_write=guard if other else None)
                stamp = self.engine.observed_at
                if not finite(stamp):
                    raise SensorError('双足逐杯输出确认缺少有效时间戳')
                reading = initial.get(str(sid), {})
                pressure = reading.get('pressure_kpa') if reading.get('valid') and reading.get('fresh') else None
                changed = bool(result['confirmed_writes'])
                self.cups[sid] = CupReadiness(sid, mode, stamp, requested_at, rid,
                                              pressure if finite(pressure) else None, changed)
                confirmed.append(sid)
                times[str(sid)] = stamp
                writes.extend(result['confirmed_writes'])
        except (SensorError, OSError) as error:
            try:
                self.engine.refresh()
            except (SensorError, OSError):
                pass
            self.last_transaction.update(outputs_known=self.engine.coils is not None, error=str(error))
            self._fault('双杯事务部分成功或未确认：'+str(error)+'；输出保持，不重发')
            self.revision += 1
            raise SensorError(self.fault) from error
        self.snapshot(pressures(), pressure_error())
        final = self.engine.observed_at
        return dict(action='suction_biped_stage', stage_command=command, stage_run=self.run,
                    profile='r5_biped', group=group, ids=list(ids), confirmed_ids=list(confirmed),
                    cup_outputs_confirmed_at=dict(times), outputs_confirmed_at=final,
                    command_requested_at=requested_at, command_confirmation_s=final-requested_at,
                    confirmed_writes=list(writes), output_writes=len(writes))
