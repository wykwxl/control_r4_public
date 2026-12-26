# 功能与用途：在八路继电器常开接线下执行指定单杯抽排气试验，记录压力与时序结果。
"""One-cup pump/vent trial with both loads on NO relay contacts."""
import datetime as dt
import json
import math
import signal
import sys
import time

from .protocol import SensorError, signed_u16
from .timing_metrics import PressureMilestones, TimingSettings


def selected_cup(config, cup_number):
    cups = config.raw.get("cups", ())
    if type(cup_number) is not int:
        raise SensorError("吸盘编号须为 1～4")
    matched = [cup for cup in cups if cup.get("cup") == cup_number]
    if len(matched) != 1:
        raise SensorError("找不到吸盘 %d 的配置" % cup_number)
    cup = matched[0]
    if (cup.get("sensor_slave") != cup_number * 4 or
            cup.get("pump_channel") != cup_number or
            cup.get("vent_channel") != cup_number + 4 or
            cup.get("pump_contact") != "NO" or cup.get("vent_contact") != "NO"):
        raise SensorError("吸盘映射或继电器触点接法与当前四吸盘方案不符")
    return cup


def _stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def run_cup_cycle(relay, sensor, cup, pump_seconds, hold_seconds, release_max_seconds,
                  interval, timing_settings=None, records_path=None,
                  clock=time.monotonic, sleeper=time.sleep):
    """Keep the NO-wired vent off, pump, stop pump, vent, then close at zero."""
    if not all(math.isfinite(value) for value in
               (pump_seconds, hold_seconds, release_max_seconds, interval)):
        raise SensorError("测试时间须为有限数")
    if pump_seconds <= 0 or hold_seconds < 0 or release_max_seconds <= 0:
        raise SensorError("抽气和放气上限须大于零，保压时间不得为负")
    if not 0.1 <= interval <= 10:
        raise SensorError("采样间隔须在 0.1～10 秒")
    pump_channel, valve_channel = cup["pump_channel"], cup["vent_channel"]
    if (cup["pump_contact"], cup["vent_contact"]) != ("NO", "NO"):
        raise SensorError("继电器触点接法与当前程序不符")
    identity = relay.read_identity()
    if identity["address"] != relay.config.slave or identity["baud"] != relay.config.baud:
        raise SensorError("继电器地址或波特率读回不符，未切换输出")
    initial_coils = relay.read_coils()
    if len(initial_coils) != 8 or any(initial_coils):
        raise SensorError("单杯循环前 CH1～CH8 须全部 OFF；逐腿测试期间请只用 gait 命令")
    try:
        unit = sensor.read(0x0015)[0]
        baseline = signed_u16(sensor.read_pressure_raw()) / 10
    except (SensorError, OSError) as exc:
        raise SensorError("传感器 ID %d 读数预检失败，未切换泵阀：%s" %
                          (cup["sensor_slave"], exc)) from exc
    if unit != 1:
        raise SensorError("传感器单位须为 kPa，未切换输出")
    settings = timing_settings or TimingSettings.from_dict({})
    started_wall = dt.datetime.now().astimezone()
    pump_timing = PressureMilestones(1, baseline, settings)
    pump_started = None
    pump_off_at = None
    release_started = None
    release_timing = None
    last_pressure = baseline
    result = "error"
    cleanup_errors = []
    signals = tuple(item for item in
                    (signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None))
                    if item is not None)
    previous = {item: signal.getsignal(item) for item in signals}
    for item in signals:
        signal.signal(item, _stop_signal)
    print("吸盘 %d：传感器 ID %d；泵 CH%d COM+NO，阀 CH%d COM+NO；起始压力 %.1f kPa。" %
          (cup["cup"], cup["sensor_slave"], pump_channel, valve_channel, baseline), flush=True)
    print("继电器阀通道 OFF = 阀断电关气；继电器阀通道 ON = 阀通电放气。", flush=True)
    try:
        relay.set_channel(valve_channel, False)
        print("CH%d OFF → 电磁阀断电、N1/N2 关闭。" % valve_channel, flush=True)
        relay.set_channel(pump_channel, True)
        pump_started = clock()
        print("CH%d ON → 气泵通电抽气。" % pump_channel, flush=True)
        while True:
            sample_start = clock()
            raw = sensor.read_pressure_raw()
            last_pressure = signed_u16(raw) / 10
            coils = relay.read_coils()
            if not coils[pump_channel - 1] or coils[valve_channel - 1]:
                raise SensorError("抽气时泵/阀继电器读回与目标不符")
            elapsed = clock() - pump_started
            print("抽气 %.2fs  压力 %.1f kPa  泵=通电  阀=断电" % (elapsed, last_pressure), flush=True)
            for message in pump_timing.feed(elapsed, last_pressure, raw):
                print("  计时：" + message, flush=True)
            if elapsed >= pump_seconds:
                break
            sleeper(min(max(0, interval - (clock() - sample_start)),
                        max(0, pump_seconds - (clock() - pump_started))))
        relay.set_channel(pump_channel, False)
        pump_off_at = clock()
        print("CH%d OFF → 气泵断电；CH%d 仍 OFF → 阀断电、气路关闭。" %
              (pump_channel, valve_channel), flush=True)
        hold_started = clock()
        while hold_seconds > 0 and clock() - hold_started < hold_seconds:
            sample_start = clock()
            last_pressure = signed_u16(sensor.read_pressure_raw()) / 10
            coils = relay.read_coils()
            if coils[pump_channel - 1] or coils[valve_channel - 1]:
                raise SensorError("保压时泵/阀继电器读回与目标不符")
            print("保压 %.2fs  压力 %.1f kPa  泵=断电  阀=断电" %
                  (clock() - hold_started, last_pressure), flush=True)
            sleeper(min(max(0, interval - (clock() - sample_start)),
                        max(0, hold_seconds - (clock() - hold_started))))
        release_baseline = last_pressure
        relay.set_channel(valve_channel, True)
        release_started = clock()
        print("CH%d ON → 电磁阀通电，N1/N2 打开放气；气泵保持断电。" % valve_channel, flush=True)
        release_timing = PressureMilestones(
            2, release_baseline, settings, zero_origin_label="阀通电后",
            confirm_zero_without_vacuum=True)
        if not release_timing.zero_measurement_valid:
            print("放气前无有效负压；仍观察零压，回零用时无效。", flush=True)
        while True:
            sample_start = clock()
            raw = sensor.read_pressure_raw()
            pressure = signed_u16(raw) / 10
            coils = relay.read_coils()
            if coils[pump_channel - 1] or not coils[valve_channel - 1]:
                raise SensorError("放气时泵/阀继电器读回与目标不符")
            elapsed = clock() - release_started
            print("放气 %.2fs  压力 %.1f kPa  泵=断电  阀=通电" % (elapsed, pressure), flush=True)
            for message in release_timing.feed(elapsed, pressure, raw):
                print("  计时：" + message, flush=True)
            if release_timing.zero_confirmed_s is not None:
                result = "completed" if release_timing.zero_measurement_valid else "no_vacuum"
                break
            if elapsed >= release_max_seconds:
                result = "zero_timeout"
                break
            sleeper(min(max(0, interval - (clock() - sample_start)),
                        max(0, release_max_seconds - (clock() - release_started))))
        if result == "zero_timeout":
            raise SensorError("吸盘 %d 放气超时，未确认零压" % cup["cup"])
        relay.set_channel(valve_channel, False)
        print("零压已确认；CH%d OFF → 电磁阀断电、N1/N2 关闭。" % valve_channel, flush=True)
        return {"pump": pump_timing.summary(), "release": release_timing.summary(),
                "result": result}
    finally:
        for item in signals:
            signal.signal(item, signal.SIG_IGN)
        try:
            for channel, enabled in ((pump_channel, False), (valve_channel, False)):
                last_error = None
                for attempt in range(3):
                    try:
                        relay.set_channel(channel, enabled)
                        last_error = None
                        break
                    except (SensorError, OSError) as exc:
                        last_error = exc
                        if attempt < 2:
                            time.sleep(0.1)
                if last_error is not None:
                    cleanup_errors.append("CH%d: %s" % (channel, last_error))
            if records_path is not None:
                event = {
                    "time": started_wall.isoformat(timespec="seconds"),
                    "cup": cup["cup"], "sensor_slave": cup["sensor_slave"],
                    "pump_channel": pump_channel, "valve_channel": valve_channel,
                    "valve_contact": "NO", "result": result,
                    "pump_seconds": round(pump_off_at - pump_started, 2)
                    if pump_off_at is not None and pump_started is not None else None,
                    "baseline_kpa": baseline, "last_pump_kpa": last_pressure,
                    "pump_metrics": pump_timing.summary(),
                    "release_metrics": release_timing.summary() if release_timing else None,
                    "cleanup_errors": cleanup_errors,
                }
                try:
                    with records_path.open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps(event, ensure_ascii=False) + "\n")
                except OSError as exc:
                    print("重要记录写入失败：%s" % exc, file=sys.stderr, flush=True)
        finally:
            for item, handler in previous.items():
                signal.signal(item, handler)
        if cleanup_errors:
            print("紧急：继电器停泵/关阀状态未确认，请切断相应负载电源：" + "; ".join(cleanup_errors),
                  file=sys.stderr, flush=True)
            raise SensorError("吸盘 %d 继电器最终状态未确认" % cup["cup"])
        if result not in ("completed", "no_vacuum"):
            print("测试异常结束：泵继电器 OFF，阀继电器 OFF（按 COM+NO 接线，两者断电）；压力未必已回零。",
                  file=sys.stderr, flush=True)
