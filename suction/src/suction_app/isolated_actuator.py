# 功能与用途：在八路继电器上单独定时测试指定气泵或排气阀，不同时操作其他执行器。
"""Timed test of just one pump or one vent valve on the eight-channel relay."""
import datetime as dt
import json
import math
import signal
import sys
import time

from .protocol import SensorError, signed_u16
from .timing_metrics import PressureMilestones, TimingSettings


def _stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def run_isolated_actuator(relay, sensor, cup, kind, seconds,
                          zero_max_seconds, interval, timing_settings=None,
                          records_path=None, clock=time.monotonic,
                          sleeper=time.sleep):
    """Switch only the selected channel; keep the paired channel OFF."""
    if kind not in ("pump", "valve"):
        raise SensorError("单路测试类型须为 pump 或 valve")
    if not all(math.isfinite(value) for value in (seconds, zero_max_seconds, interval)):
        raise SensorError("测试时间须为有限数")
    if seconds <= 0 or zero_max_seconds <= 0 or not 0.1 <= interval <= 10:
        raise SensorError("工作秒数、回零等待上限须大于零；采样间隔须为 0.1～10 秒")
    if (cup["pump_contact"], cup["vent_contact"]) != ("NO", "NO"):
        raise SensorError("泵阀触点接法与当前程序不符")
    channel = cup["pump_channel"] if kind == "pump" else cup["vent_channel"]
    identity = relay.read_identity()
    if identity["address"] != relay.config.slave or identity["baud"] != relay.config.baud:
        raise SensorError("继电器地址或波特率读回不符，未切换输出")
    coils = relay.read_coils()
    if len(coils) != 8 or any(coils):
        raise SensorError("单路测试前 CH1～CH8 必须全部为 OFF，未切换输出")
    try:
        unit = sensor.read(0x0015)[0]
        baseline = signed_u16(sensor.read_pressure_raw()) / 10
    except (SensorError, OSError) as exc:
        raise SensorError("传感器 ID %d 预检失败，未切换输出：%s" %
                          (cup["sensor_slave"], exc)) from exc
    if unit != 1:
        raise SensorError("传感器单位不是 kPa，未切换输出")

    settings = timing_settings or TimingSettings.from_dict({})
    active_timing = PressureMilestones(
        1 if kind == "pump" else 2, baseline, settings,
        zero_origin_label="阀通电后", confirm_zero_without_vacuum=True)
    zero_timing = None
    started_wall = dt.datetime.now().astimezone()
    last_pressure = baseline
    active_started = None
    active_stopped = None
    result = "error"
    cleanup_error = None
    signals = tuple(item for item in
                    (signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None))
                    if item is not None)
    previous = {item: signal.getsignal(item) for item in signals}
    for item in signals:
        signal.signal(item, _stop_signal)
    label = "气泵" if kind == "pump" else "电磁阀"
    print("吸盘 %d / ID %d：只测试%s CH%d；另一路保持 OFF；起始 %.1f kPa。" %
          (cup["cup"], cup["sensor_slave"], label, channel, baseline), flush=True)
    try:
        relay.set_channel(channel, True)
        active_started = clock()
        print("CH%d ON → %s通电。" % (channel, label), flush=True)
        while True:
            sample_started = clock()
            raw = sensor.read_pressure_raw()
            last_pressure = signed_u16(raw) / 10
            coils = relay.read_coils()
            if len(coils) != 8 or not coils[channel - 1] or any(
                    value for index, value in enumerate(coils) if index != channel - 1):
                raise SensorError("单路工作时继电器读回与目标不符")
            elapsed = clock() - active_started
            print("%s %.2fs  压力 %.1f kPa" % (label, elapsed, last_pressure), flush=True)
            for message in active_timing.feed(elapsed, last_pressure, raw):
                print("  计时：" + message, flush=True)
            if elapsed >= seconds:
                break
            sleeper(min(max(0, interval - (clock() - sample_started)),
                        max(0, seconds - (clock() - active_started))))

        if kind == "pump":
            relay.set_channel(channel, False)
            active_stopped = clock()
            print("CH%d OFF → 气泵断电；阀始终断电，观察自然回零。" % channel,
                  flush=True)
            zero_timing = PressureMilestones(
                2, last_pressure, settings, zero_origin_label="停泵后",
                confirm_zero_without_vacuum=True)
            observed_from = active_stopped
        else:
            observed_from = clock()
            zero_timing = active_timing
            if active_timing.zero_confirmed_s is not None:
                result = "completed" if active_timing.zero_measurement_valid else "no_vacuum"

        while result == "error":
            sample_started = clock()
            raw = sensor.read_pressure_raw()
            last_pressure = signed_u16(raw) / 10
            coils = relay.read_coils()
            expected = kind == "valve"
            if len(coils) != 8 or coils[channel - 1] != expected or any(
                    value for index, value in enumerate(coils) if index != channel - 1):
                raise SensorError("回零观察时继电器读回与目标不符")
            elapsed = clock() - (active_started if kind == "valve" else observed_from)
            print("%s回零观察 %.2fs  压力 %.1f kPa" %
                  ("阀通电" if kind == "valve" else "自然", elapsed, last_pressure),
                  flush=True)
            for message in zero_timing.feed(elapsed, last_pressure, raw):
                print("  计时：" + message, flush=True)
            if zero_timing.zero_confirmed_s is not None:
                result = "completed" if zero_timing.zero_measurement_valid else "no_vacuum"
                break
            if clock() - observed_from >= zero_max_seconds:
                result = "zero_timeout"
                raise SensorError("吸盘 %d 在 %.1f 秒内未确认回零" %
                                  (cup["cup"], zero_max_seconds))
            sleeper(min(max(0, interval - (clock() - sample_started)),
                        max(0, zero_max_seconds - (clock() - observed_from))))
        if kind == "valve":
            relay.set_channel(channel, False)
            active_stopped = clock()
            print("回零已确认；CH%d OFF → 电磁阀断电关闭。" % channel, flush=True)
        return {"result": result, "active": active_timing.summary(),
                "zero": zero_timing.summary()}
    finally:
        for item in signals:
            signal.signal(item, signal.SIG_IGN)
        try:
            for attempt in range(3):
                try:
                    relay.set_channel(channel, False)
                    cleanup_error = None
                    break
                except (SensorError, OSError) as exc:
                    cleanup_error = exc
                    if attempt < 2:
                        time.sleep(0.1)
            if records_path is not None:
                event = {
                    "time": started_wall.isoformat(timespec="seconds"),
                    "kind": kind, "cup": cup["cup"],
                    "sensor_slave": cup["sensor_slave"], "channel": channel,
                    "result": result, "baseline_kpa": baseline,
                    "last_kpa": last_pressure,
                    "requested_seconds": seconds,
                    "actual_on_seconds": round(active_stopped - active_started, 2)
                    if active_stopped is not None and active_started is not None else None,
                    "active_metrics": active_timing.summary(),
                    "zero_metrics": zero_timing.summary() if zero_timing else None,
                    "cleanup_error": str(cleanup_error) if cleanup_error else None,
                }
                try:
                    with records_path.open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps(event, ensure_ascii=False) + "\n")
                except OSError as exc:
                    print("重要记录写入失败：%s" % exc, file=sys.stderr, flush=True)
        finally:
            for item, handler in previous.items():
                signal.signal(item, handler)
        if cleanup_error is not None:
            raise SensorError("CH%d OFF 未确认，请切断对应负载电源：%s" %
                              (channel, cleanup_error))
        if result not in ("completed", "no_vacuum"):
            print("单路测试异常结束：已尝试关闭 CH%d；压力未必回零。" % channel,
                  file=sys.stderr, flush=True)
