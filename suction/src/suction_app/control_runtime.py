# 功能与用途：提供原吸盘交互式压力循环及输出预览，用于板端压力控制逻辑检查。
"""Interactive pressure loop for the TQ3588, with preview-only outputs."""
import datetime as dt
import json
import select
import sys
import time

from .protocol import SensorError, signed_u16
from .suction_logic import SuctionLogic


class PreviewOutputs:
    """Shows requested pump/vent changes; never touches relay hardware."""

    def __init__(self):
        self.last = {"pump": False, "vent": False}

    def apply(self, outputs):
        if outputs["pump"] and outputs["vent"]:
            raise SensorError("禁止泵和排气阀同时开启")
        if outputs != self.last:
            print("模拟输出：泵=%s，排气阀=%s（未接继电器）" % (
                "通电" if outputs["pump"] else "断电",
                "通电排气" if outputs["vent"] else "断电",
            ), flush=True)
            self.last = dict(outputs)

    def close(self):
        self.apply({"pump": False, "vent": False})


class PressureControlRuntime:
    def __init__(self, sensor, settings, paths, interval, outputs=None, input_stream=None):
        if interval < 0.05:
            raise SensorError("控制采样间隔至少 0.05 秒")
        self.sensor = sensor
        self.logic = SuctionLogic(settings)
        self.paths = paths
        self.interval = interval
        self.outputs = outputs or PreviewOutputs()
        self.input_stream = input_stream or sys.stdin
        self.input_open = True
        self.event_path = paths.records / "control_events.jsonl"

    def _event(self, stamp):
        item = {
            "time": stamp,
            "state": self.logic.state,
            "reason": self.logic.reason,
            "pressure_kpa": self.logic.pressure_kpa,
            "pump": self.logic.outputs["pump"],
            "vent": self.logic.outputs["vent"],
            "output_mode": "preview",
        }
        with self.event_path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(item, ensure_ascii=False) + "\n")
        print("状态：%s；%s" % (self.logic.state, self.logic.reason), flush=True)
        self.outputs.apply(self.logic.outputs)

    def _command(self, text, now):
        name = text.strip().lower()
        if name in ("", "status"):
            print("当前：%s，压力=%s，泵=%s，排气阀=%s" % (
                self.logic.state,
                "未知" if self.logic.pressure_kpa is None else "%.1f kPa" % self.logic.pressure_kpa,
                "通电" if self.logic.outputs["pump"] else "断电",
                "通电排气" if self.logic.outputs["vent"] else "断电",
            ), flush=True)
            return False
        if name in ("quit", "exit"):
            return True
        try:
            if self.logic.command(name, now):
                self._event(dt.datetime.now().astimezone().isoformat(timespec="seconds"))
        except SensorError as exc:
            print("指令拒绝：" + str(exc), flush=True)
        return False

    def run(self, start=False, count=0):
        if count < 0:
            raise SensorError("count 不能为负数")
        unit = self.sensor.read(0x0015)[0]
        if unit != 1:
            raise SensorError("控制程序要求传感器当前单位为 kPa，实际单位代码=%d" % unit)
        first_pressure = signed_u16(self.sensor.read_pressure_raw()) / 10
        now = time.monotonic()
        if self.logic.sample(first_pressure, now):
            raise SensorError(self.logic.reason)
        s = self.logic.settings
        print("控制预览：持续读压；所有泵阀输出仅在终端显示，不会操作继电器。")
        print("阈值%s：吸附 %.1f，补抽 %.1f，释放确认 %.1f kPa" % (
            "（待实测确认）" if not s.thresholds_confirmed else "",
            s.attach_kpa, s.restart_kpa, s.release_kpa,
        ))
        print("输入 suction / release / status / reset / quit 后回车；Ctrl+C 停止。")
        index = 0
        try:
            self.outputs.apply(self.logic.outputs)
            if start and self.logic.command("suction", now):
                self._event(dt.datetime.now().astimezone().isoformat(timespec="seconds"))
            while count == 0 or index < count:
                begun = time.monotonic()
                if self.input_open and select.select([self.input_stream], [], [], 0)[0]:
                    line = self.input_stream.readline()
                    if line == "":
                        self.input_open = False
                    elif self._command(line, begun):
                        break
                stamp = dt.datetime.now().astimezone().isoformat(timespec="milliseconds")
                try:
                    pressure = signed_u16(self.sensor.read_pressure_raw()) / 10
                    if self.logic.sample(pressure, time.monotonic()):
                        self._event(stamp)
                    print("%s  %6.1f kPa  %-11s 泵=%s 阀=%s" % (
                        stamp, pressure, self.logic.state,
                        "通电" if self.logic.outputs["pump"] else "断电",
                        "通电排气" if self.logic.outputs["vent"] else "断电",
                    ), flush=True)
                except (SensorError, OSError) as exc:
                    if self.logic.fault(time.monotonic(), "压力读取失败: " + str(exc)):
                        self._event(stamp)
                    print(stamp + "  压力读取失败: " + str(exc), flush=True)
                index += 1
                if count and index >= count:
                    break
                time.sleep(max(0.0, self.interval - (time.monotonic() - begun)))
        finally:
            self.outputs.close()
        return self.event_path
