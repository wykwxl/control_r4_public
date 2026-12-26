# 功能与用途：定义基于压力的抽气、补气、排气和故障状态转换，与实际串口实现分离。
"""Pressure-based suction sequence, independent of serial and relay hardware."""
from dataclasses import dataclass
import math

from .protocol import SensorError


@dataclass(frozen=True)
class ControlSettings:
    attach_kpa: float
    restart_kpa: float
    release_kpa: float
    attach_stable_seconds: float
    release_stable_seconds: float
    suction_timeout_seconds: float
    thresholds_confirmed: bool

    @classmethod
    def from_dict(cls, data):
        try:
            result = cls(
                attach_kpa=float(data["attach_kpa"]),
                restart_kpa=float(data["restart_kpa"]),
                release_kpa=float(data["release_kpa"]),
                attach_stable_seconds=float(data["attach_stable_seconds"]),
                release_stable_seconds=float(data["release_stable_seconds"]),
                suction_timeout_seconds=float(data["suction_timeout_seconds"]),
                thresholds_confirmed=data["thresholds_confirmed"],
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise SensorError("control 配置缺失或格式错误: %s" % exc) from exc
        values = (
            result.attach_kpa, result.restart_kpa, result.release_kpa,
            result.attach_stable_seconds, result.release_stable_seconds,
            result.suction_timeout_seconds,
        )
        if not all(math.isfinite(value) for value in values):
            raise SensorError("control 参数必须是有限数值")
        if not (-100 <= result.attach_kpa < result.restart_kpa < result.release_kpa <= 100):
            raise SensorError("压力阈值要求 -100 ≤ attach < restart < release ≤ 100 kPa")
        if min(result.attach_stable_seconds, result.release_stable_seconds) < 0:
            raise SensorError("稳定时间不能小于 0")
        if result.suction_timeout_seconds <= result.attach_stable_seconds:
            raise SensorError("抽气超时必须大于吸附稳定时间")
        if type(result.thresholds_confirmed) is not bool:
            raise SensorError("thresholds_confirmed 必须为 true 或 false")
        return result


class SuctionLogic:
    """Commands and pressure samples yield a state and two independent outputs."""

    def __init__(self, settings):
        self.settings = settings
        self.state = "IDLE"
        self.reason = "启动待机"
        self.pressure_kpa = None
        self.phase_started = None
        self.stable_started = None

    @property
    def outputs(self):
        return {
            "pump": self.state == "EVACUATING",
            "vent": self.state == "RELEASING",
        }

    def _enter(self, state, now, reason):
        if state == self.state:
            return False
        self.state = state
        self.reason = reason
        self.phase_started = now
        self.stable_started = None
        return True

    def command(self, name, now):
        if name == "suction":
            if self.state in ("IDLE", "HOLDING"):
                return self._enter("EVACUATING", now, "收到吸附指令")
            raise SensorError("当前 %s 状态不能开始吸附" % self.state)
        if name == "release":
            if self.state != "FAULT":
                return self._enter("RELEASING", now, "收到释放指令")
            raise SensorError("故障状态需先检查并 reset，不能直接排气")
        if name == "reset":
            if self.state == "FAULT":
                return self._enter("IDLE", now, "人工复位")
            raise SensorError("仅故障状态可以 reset")
        raise SensorError("未知控制指令: " + name)

    def sample(self, pressure_kpa, now):
        if not math.isfinite(pressure_kpa) or not -100 <= pressure_kpa <= 100:
            return self.fault(now, "压力超出 JC-101 量程")
        self.pressure_kpa = pressure_kpa
        if self.state == "EVACUATING":
            if pressure_kpa <= self.settings.attach_kpa:
                if self.stable_started is None:
                    self.stable_started = now
                if now - self.stable_started >= self.settings.attach_stable_seconds:
                    return self._enter("HOLDING", now, "真空达到吸附阈值并稳定")
            else:
                self.stable_started = None
            if now - self.phase_started >= self.settings.suction_timeout_seconds:
                return self.fault(now, "抽气超时，未达到吸附阈值")
        elif self.state == "HOLDING":
            if pressure_kpa >= self.settings.restart_kpa:
                return self._enter("EVACUATING", now, "真空不足，开始补抽")
        elif self.state == "RELEASING":
            if pressure_kpa >= self.settings.release_kpa:
                if self.stable_started is None:
                    self.stable_started = now
                if now - self.stable_started >= self.settings.release_stable_seconds:
                    return self._enter("IDLE", now, "压力回到释放确认阈值并稳定")
            else:
                self.stable_started = None
        return False

    def fault(self, now, reason):
        return self._enter("FAULT", now, reason)
