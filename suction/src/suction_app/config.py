# 功能与用途：加载并校验吸盘项目配置、设备参数和压力控制设置。
"""Project configuration loading and validation."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

from .protocol import SensorError
from .timing_metrics import TimingSettings


@dataclass(frozen=True)
class SensorConfig:
    model: str
    output_type: str
    port: str
    baud: int
    slave: int
    timeout: float


@dataclass(frozen=True)
class ProjectConfig:
    root: Path
    raw: dict
    sensor: SensorConfig
    interval: float
    profiles: dict
    runtime_commands: tuple


def load_config(project_root):
    root = Path(project_root).resolve()
    path = root / "config" / "project.json"
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
        sensor = raw["sensor"]
        model = str(sensor["model"])
        output_type = str(sensor["output_type"]).upper()
        port = str(sensor["port"])
        baud = int(sensor["baud"])
        slave = int(sensor["slave"])
        timeout = float(sensor["timeout_seconds"])
        interval = float(raw["monitor"]["interval_seconds"])
        profiles = raw.get("mode_profiles", {})
        runtime_commands = tuple(raw.get("logging", {}).get("runtime_commands", ()))
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
        raise SensorError("项目配置读取失败: %s (%s)" % (path, exc)) from exc
    if model != "JC-101-RS485-P":
        raise SensorError("当前程序只允许已确认的 JC-101-RS485-P，配置为: " + model)
    if output_type != "PNP":
        raise SensorError("当前硬件已确认为 PNP，配置不匹配")
    if not port.startswith("/dev/") or Path(port).name in ("ttyFIQ0", "console", "tty"):
        raise SensorError("串口节点无效或是控制台: " + port)
    if baud not in (9600, 19200, 38400, 115200):
        raise SensorError("不支持的波特率")
    if not 1 <= slave <= 247 or not 0 < timeout <= 30 or not math.isfinite(interval) or interval < 0.05:
        raise SensorError("从站地址、超时或监控间隔配置无效")
    manual_test = raw.get("manual_test", {})
    if not isinstance(manual_test, dict):
        raise SensorError("manual_test 配置必须为对象")
    for name in ("pump_seconds", "valve_seconds", "cycle_vent_max_seconds", "natural_release_max_seconds"):
        try:
            seconds = float(manual_test.get(name, 0.0 if name.endswith("max_seconds") else 2.0))
        except (TypeError, ValueError) as exc:
            raise SensorError("manual_test.%s 必须是秒数" % name) from exc
        if not math.isfinite(seconds) or seconds < 0:
            raise SensorError("manual_test.%s 须为非负有限秒数" % name)
        manual_test[name] = seconds
    raw["manual_test"] = manual_test
    pump_loop = raw.get("pump_loop", {})
    if not isinstance(pump_loop, dict):
        raise SensorError("pump_loop 配置必须为对象")
    cycles = pump_loop.get("cycles", 10)
    if type(cycles) is not int or not 1 <= cycles <= 100:
        raise SensorError("pump_loop.cycles 须为 1～100 的整数")
    pump_loop["cycles"] = cycles
    for name, default in (("min_pump_seconds", 5.0), ("pump_max_seconds", 30.0),
                          ("release_max_seconds", 30.0)):
        try:
            pump_loop[name] = float(pump_loop.get(name, default))
        except (TypeError, ValueError) as exc:
            raise SensorError("pump_loop.%s 必须是秒数" % name) from exc
        if not math.isfinite(pump_loop[name]):
            raise SensorError("pump_loop.%s 须为有限数" % name)
    if (pump_loop["min_pump_seconds"] < 0 or pump_loop["pump_max_seconds"] <= 0 or
            pump_loop["min_pump_seconds"] > pump_loop["pump_max_seconds"] or
            pump_loop["release_max_seconds"] <= 0):
        raise SensorError("pump_loop 抽气及回零时间上限配置无效")
    raw["pump_loop"] = pump_loop
    TimingSettings.from_dict(raw.get("timing", {}))
    for name, profile in profiles.items():
        if not isinstance(profile, dict) or profile.get("kind") not in ("easy", "hys", "window"):
            raise SensorError("模式配置无效: " + str(name))
        if profile.get("polarity") not in ("no", "nc"):
            raise SensorError("模式配置的 polarity 无效: " + str(name))
    allowed_log_commands = {"doctor", "probe", "status", "monitor", "backup", "mode", "profile", "restore", "actuators", "control", "relay-probe", "pump-test", "valve-test", "cycle-test", "natural-cycle-test", "overlap-test", "pump-loop", "cup-cycle", "all-cycle", "pump", "valve", "gait"}
    if any(command not in allowed_log_commands for command in runtime_commands):
        raise SensorError("logging.runtime_commands 包含未知命令")
    return ProjectConfig(
        root=root,
        raw=raw,
        sensor=SensorConfig(model, output_type, port, baud, slave, timeout),
        interval=interval,
        profiles=profiles,
        runtime_commands=runtime_commands,
    )
