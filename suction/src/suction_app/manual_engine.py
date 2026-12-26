# 功能与用途：执行手动继电器事务、输出回读及单杯交接，供吸盘后台和分段控制器复用。
"""Manual relay transactions and overlapping one-cup handoff. No motor calls."""
import time

from .manual_config import IDS
from .protocol import SensorError


class ManualEngine:
    def __init__(self, relay, settings, clock=time.monotonic):
        self.relay, self.settings, self.clock = relay, settings, clock
        self.coils = None
        self.observed_at = None
        self.error = None
        self.identity = None

    def verify_identity(self):
        try:
            identity = self.relay.read_identity()
            self.identity = identity
            if (identity.get('address') != self.settings.relay.slave or
                    identity.get('baud') != self.settings.relay.baud or
                    identity.get('version') != self.settings.expected_version):
                raise SensorError('继电器地址／波特率／固件版本与配置不符，未写输出')
        except (SensorError, OSError) as error:
            self.error = str(error)
            raise

    def refresh(self):
        try:
            coils = list(self.relay.read_coils())
            if len(coils) != 8 or any(type(x) is not bool for x in coils):
                raise SensorError('继电器八路状态不完整')
            self.coils, self.observed_at, self.error = coils, self.clock(), None
            return list(coils)
        except (SensorError, OSError) as error:
            self.error = str(error)
            raise

    def execute(self, action, ids, before_write=None):
        if (action not in ('pump', 'off', 'vent') or not isinstance(ids, (list, tuple)) or not ids or
                any(type(sid) is not int or sid not in IDS for sid in ids) or len(set(ids)) != len(ids)):
            raise SensorError('无效的手动吸盘动作或传感器ID')
        self.verify_identity()
        before = self.refresh()
        cups = [self.settings.cups[sid] for sid in ids]
        # Break before make across the selected set; never alter other cups.
        if action == 'pump':
            writes = [(cup['vent_channel'], False) for cup in cups] + [(cup['pump_channel'], True) for cup in cups]
        else:
            writes = [(cup['pump_channel'], False) for cup in cups] + [(cup['vent_channel'], action == 'vent') for cup in cups]
        return self._apply(action, ids, before, writes, before_write)

    def gait(self, target):
        """One vent remains ON; other pumps run, with no pressure wait in handoff."""
        if target != 'finish' and (type(target) is not int or target not in IDS):
            raise SensorError('逐腿目标须为4／8／12／16或finish')
        self.verify_identity()
        before = self.refresh()
        supports = [sid for sid in IDS if sid != target]
        # Restore all supporting cups first, including the previous vented cup.
        # The same Modbus bus uses consecutive verified writes, not parallel I/O.
        writes = [(self.settings.cups[sid]['vent_channel'], False) for sid in supports]
        writes += [(self.settings.cups[sid]['pump_channel'], True) for sid in supports]
        if target != 'finish':
            cup = self.settings.cups[target]
            writes += [(cup['pump_channel'], False), (cup['vent_channel'], True)]
        result = self._apply('gait', [] if target == 'finish' else [target], before, writes)
        result.update(target=target, support_ids=supports, pressure_wait_before_handoff=False)
        return result

    def _apply(self, action, ids, before, writes, before_write=None):
        expected = list(before)
        started = self.clock()
        confirmed_writes = []
        try:
            for channel, enabled in writes:
                if expected[channel-1] != enabled:
                    if before_write is not None:
                        before_write(channel, enabled)
                    self.relay.set_channel(channel, enabled)
                    confirmed_writes.append(dict(channel=channel, enabled=enabled,
                                                 confirmed_elapsed_s=round(self.clock()-started, 6)))
                expected[channel-1] = enabled
            after = self.refresh()
            if after != expected:
                raise SensorError('八路读回与预期不符（含未选通道）；未自动修复或重复动作')
            return {'action': action, 'ids': list(ids), 'before_coils': before, 'after_coils': after,
                    'confirmed_writes': confirmed_writes, 'elapsed_s': round(self.clock()-started, 6)}
        except (SensorError, OSError) as error:
            self.error = str(error)
            # A write can take effect even when its reply is lost. Mark unknown;
            # the periodic read will reconcile it, without replaying the write.
            self.coils = None
            raise SensorError('动作未确认，泵阀可能处于中间状态；没有自动全关或重发。先status核对：'+str(error)) from error

    def close(self):
        """Deliberately preserve physical outputs on service exit."""
        pass
