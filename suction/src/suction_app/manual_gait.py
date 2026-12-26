# 功能与用途：根据压力与采样新鲜度显示逐腿就绪提示，不写继电器或自动推进电机动作。
"""Pressure readiness display only. Never writes outputs or advances a leg."""
import math
import time

from .manual_config import IDS
from .protocol import SensorError

GAIT_REVISION = 1
DEFAULT_AFTER_ZERO_SECONDS = 2.0


def after_zero_seconds(value):
    if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 60:
        raise SensorError('零压后提示等待须为0～60秒；此参数不会定时关闭阀')
    return float(value)


class ManualGaitMonitor:
    def __init__(self, clock=time.monotonic, max_sample_gap_seconds=1.2):
        self.clock = clock
        self.max_sample_gap_seconds = max_sample_gap_seconds
        self.target = None
        self.phase = 'idle'
        self.request_id = None
        self.started_at = None
        self.after_zero_s = DEFAULT_AFTER_ZERO_SECONDS
        self.zero_tolerance_kpa = 0.5
        self.zero_stable_seconds = 0.6
        self.reason = None
        self._reset_measurement()

    def _reset_measurement(self):
        self.zero_from = self.zero_confirmed_at = self.last_sample_at = None
        self.stable_s = self.after_s = 0.0

    def start(self, target, request_id, wait_seconds=DEFAULT_AFTER_ZERO_SECONDS):
        if target != 'finish' and (type(target) is not int or target not in IDS):
            raise SensorError('逐腿目标无效')
        self.after_zero_s = after_zero_seconds(wait_seconds)
        self.target = target if target != 'finish' else None
        self.phase = 'waiting_zero' if self.target is not None else 'all_pumping'
        self.request_id, self.started_at = request_id, self.clock()
        self.reason = None
        self._reset_measurement()

    def invalidate(self, reason, phase='manual_override'):
        self.target, self.phase, self.reason = None, phase, reason
        self._reset_measurement()

    def snapshot(self, pressures, relay_ok=True, pressure_error=None):
        if self.target is not None:
            reading = pressures[str(self.target)]
            stamp, pressure = reading.get('sample_at'), reading.get('pressure_kpa')
            valid = (not pressure_error and reading.get('valid') and reading.get('fresh') and
                     type(stamp) in (int, float) and math.isfinite(stamp) and
                     type(pressure) in (int, float) and math.isfinite(pressure))
            if not relay_ok or not valid:
                self._reset_measurement()
                self.phase = 'unavailable'
                self.reason = '继电器状态未确认' if not relay_ok else '压力无效／陈旧；未自动切换泵阀'
            elif stamp <= self.started_at:
                self._reset_measurement()
                self.phase, self.reason = 'waiting_zero', '等待本次切换后的新压力采样'
            elif self.last_sample_at is None or stamp > self.last_sample_at:
                if self.last_sample_at is not None and stamp-self.last_sample_at > self.max_sample_gap_seconds:
                    self._reset_measurement()
                self.last_sample_at = stamp
                self.reason = None
                if abs(pressure) > self.zero_tolerance_kpa:
                    self.zero_from = self.zero_confirmed_at = None
                    self.stable_s = self.after_s = 0.0
                    self.phase = 'waiting_zero'
                else:
                    if self.zero_from is None:
                        self.zero_from = stamp
                    self.stable_s = max(0.0, stamp-self.zero_from)
                    if self.zero_confirmed_at is None and self.stable_s+1e-9 >= self.zero_stable_seconds:
                        self.zero_confirmed_at = stamp
                    self.after_s = 0.0 if self.zero_confirmed_at is None else max(0.0, stamp-self.zero_confirmed_at)
                    self.phase = ('confirming_zero' if self.zero_confirmed_at is None else
                                  'ready' if self.after_s+1e-9 >= self.after_zero_s else 'settling')
        return dict(revision=GAIT_REVISION, target_id=self.target, phase=self.phase,
                    ready=self.phase == 'ready', request_id=self.request_id, reason=self.reason,
                    zero_tolerance_kpa=self.zero_tolerance_kpa, zero_stable_seconds=self.zero_stable_seconds,
                    zero_observed_s=round(self.stable_s, 3), after_zero_s=self.after_zero_s,
                    after_zero_observed_s=round(self.after_s, 3),
                    support_ids=[sid for sid in IDS if sid != self.target] if self.phase not in ('idle', 'manual_override', 'unconfirmed') else [],
                    valve_held_until_next_command=True, automatic_leg_motion=False,
                    pressure_wait_before_handoff=False)
