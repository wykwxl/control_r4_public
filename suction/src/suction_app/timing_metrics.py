# 功能与用途：统计手动抽排气试验的压力里程碑、稳定时间和有效采样，用于参数比较。
"""Measured pressure milestones for manual pump and vent tests."""
from collections import deque
from dataclasses import dataclass
import math

from .protocol import SensorError


@dataclass(frozen=True)
class TimingSettings:
    pump_min_drop_kpa: float
    pump_stable_band_kpa: float
    pump_stable_window_seconds: float
    zero_tolerance_kpa: float
    zero_stable_seconds: float

    @classmethod
    def from_dict(cls, data):
        defaults = {
            "pump_min_drop_kpa": 1.0,
            "pump_stable_band_kpa": 0.5,
            "pump_stable_window_seconds": 1.5,
            "zero_tolerance_kpa": 0.5,
            "zero_stable_seconds": 0.6,
        }
        if not isinstance(data, dict):
            raise SensorError("timing 配置必须为对象")
        try:
            values = {name: float(data.get(name, default)) for name, default in defaults.items()}
        except (TypeError, ValueError) as exc:
            raise SensorError("timing 参数必须为数字") from exc
        if not all(math.isfinite(value) for value in values.values()):
            raise SensorError("timing 参数必须为有限数")
        if values["pump_min_drop_kpa"] <= 0 or values["pump_stable_band_kpa"] < 0:
            raise SensorError("泵最小压降须大于 0，稳定波动范围不能为负")
        if values["pump_stable_window_seconds"] <= 0:
            raise SensorError("泵稳定观察时间须大于 0")
        if values["zero_tolerance_kpa"] < 0 or values["zero_stable_seconds"] < 0:
            raise SensorError("零压容差和保持时间不能为负")
        return cls(**values)


class PressureMilestones:
    def __init__(self, channel, baseline_kpa, settings, zero_origin_label="放气后",
                 confirm_zero_without_vacuum=False):
        self.channel = channel
        self.baseline_kpa = baseline_kpa
        self.settings = settings
        self.pump_window = deque()
        self.time_to_stable_s = None
        self.stable_pressure_kpa = None
        self.zero_enter_s = None
        self.zero_first_ever_s = None
        self.zero_confirmed_s = None
        self.exact_zero_first_s = None
        self.zero_measurement_valid = baseline_kpa < -settings.zero_tolerance_kpa
        self.zero_origin_label = zero_origin_label
        self.confirm_zero_without_vacuum = confirm_zero_without_vacuum

    def feed(self, elapsed, pressure_kpa, raw):
        """Return milestone messages after a sample taken while output is ON."""
        messages = []
        if self.channel == 1:
            threshold = self.baseline_kpa - self.settings.pump_min_drop_kpa
            if pressure_kpa > threshold:
                if self.time_to_stable_s is not None:
                    messages.append("压力离开稳定区，重新计时")
                self.pump_window.clear()
                self.time_to_stable_s = self.stable_pressure_kpa = None
                return messages
            if (self.stable_pressure_kpa is not None and
                    abs(pressure_kpa - self.stable_pressure_kpa) > self.settings.pump_stable_band_kpa):
                messages.append("压力离开稳定区，重新计时")
                self.pump_window.clear()
                self.time_to_stable_s = self.stable_pressure_kpa = None
            self.pump_window.append((elapsed, pressure_kpa))
            pressures = [value for _, value in self.pump_window]
            while max(pressures) - min(pressures) > self.settings.pump_stable_band_kpa:
                self.pump_window.popleft()
                pressures = [value for _, value in self.pump_window]
                self.time_to_stable_s = self.stable_pressure_kpa = None
            if (self.time_to_stable_s is None and
                    elapsed - self.pump_window[0][0] >= self.settings.pump_stable_window_seconds):
                self.time_to_stable_s = round(elapsed, 2)
                self.stable_pressure_kpa = round(sum(pressures) / len(pressures), 1)
                messages.append("气泵稳定压力 %.1f kPa；启动后 %.2f 秒" %
                                (self.stable_pressure_kpa, self.time_to_stable_s))
            if self.time_to_stable_s is not None:
                while (len(self.pump_window) > 1 and
                       elapsed - self.pump_window[0][0] > self.settings.pump_stable_window_seconds):
                    self.pump_window.popleft()
        else:
            if not self.zero_measurement_valid and not self.confirm_zero_without_vacuum:
                return messages
            if raw == 0 and self.exact_zero_first_s is None:
                self.exact_zero_first_s = round(elapsed, 2)
                messages.append("首次读到精确 0.0 kPa：%s %.2f 秒" %
                                (self.zero_origin_label, self.exact_zero_first_s))
            if abs(pressure_kpa) <= self.settings.zero_tolerance_kpa:
                if self.zero_enter_s is None:
                    self.zero_enter_s = round(elapsed, 2)
                    if self.zero_first_ever_s is None:
                        self.zero_first_ever_s = self.zero_enter_s
                        messages.append("首次进入零压范围 ±%.1f kPa：%s %.2f 秒" %
                                        (self.settings.zero_tolerance_kpa, self.zero_origin_label,
                                         self.zero_enter_s))
                    else:
                        messages.append("再次进入零压范围，重新计算保持时间")
                if (self.zero_confirmed_s is None and
                        elapsed - self.zero_enter_s >= self.settings.zero_stable_seconds):
                    self.zero_confirmed_s = round(elapsed, 2)
                    messages.append("零压保持确认：%s %.2f 秒" %
                                    (self.zero_origin_label, self.zero_confirmed_s))
            else:
                if self.zero_confirmed_s is not None:
                    messages.append("压力离开零压范围，重新计时")
                self.zero_enter_s = self.zero_confirmed_s = None
        return messages

    def summary(self):
        if self.channel == 1:
            return {
                "time_to_stable_s": self.time_to_stable_s,
                "stable_pressure_kpa": self.stable_pressure_kpa,
                "pump_min_drop_kpa": self.settings.pump_min_drop_kpa,
                "pump_stable_band_kpa": self.settings.pump_stable_band_kpa,
                "pump_stable_window_seconds": self.settings.pump_stable_window_seconds,
            }
        return {
            "zero_measurement_valid": self.zero_measurement_valid,
            "time_to_zero_first_s": self.zero_first_ever_s,
            "time_to_zero_confirmed_s": self.zero_confirmed_s,
            "time_to_exact_zero_first_s": self.exact_zero_first_s,
            "zero_tolerance_kpa": self.settings.zero_tolerance_kpa,
            "zero_stable_seconds": self.settings.zero_stable_seconds,
        }
