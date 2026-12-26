# 功能与用途：执行带实时压力反馈的泵阀手动试验并处理退出清理，供原吸盘CLI调用。
"""Manual pump/vent tests with live JC-101 feedback and relay cleanup."""
import datetime as dt
import json
import math
import signal
import sys
import time

from .protocol import SensorError, signed_u16
from .timing_metrics import PressureMilestones, TimingSettings


def _pressure(sensor):
    raw = sensor.read_pressure_raw()
    out1 = sensor.read_out1()
    return raw, signed_u16(raw) / 10, out1


def _stop_signal(_signum, _frame):
    raise KeyboardInterrupt


def run_actuator_test(relay, sensor, channel, seconds, interval, records_path=None,
                      timing_settings=None, stop_at_zero=False, cycle_id=None,
                      stop_at_stable=False, min_run_seconds=0,
                      clock=time.monotonic, sleeper=time.sleep):
    """Switch only Y1 or Y2; show pressure until timeout or Ctrl+C, then verify OFF."""
    if channel not in (1, 2):
        raise SensorError("仅允许测试 Y1 气泵或 Y2 排气阀")
    if stop_at_zero and channel != 2:
        raise SensorError("仅 Y2 排气阀可使用到零压自动停止")
    if stop_at_stable and channel != 1:
        raise SensorError("仅 Y1 气泵可使用稳定压力自动停止")
    if stop_at_stable and (not math.isfinite(min_run_seconds) or min_run_seconds < 0 or
                           seconds <= 0 or min_run_seconds > seconds):
        raise SensorError("稳定压力自动停止须设置有效的最短/最长抽气时间")
    if not math.isfinite(seconds) or seconds < 0:
        raise SensorError("--seconds 须为非负有限数；0 表示持续运行")
    if not math.isfinite(interval) or not 0.1 <= interval <= 10:
        raise SensorError("--interval 须在 0.1～10 秒")
    identity = relay.read_identity()
    if identity["address_register"] != relay.config.slave or identity["baud_register"] != relay.config.baud:
        raise SensorError("继电器站号/波特率寄存器与当前通讯配置不符")
    if any(mode != 0 for mode in identity["modes"][:2]):
        raise SensorError("Y1/Y2 必须为普通模式 0")
    if any(relay.read_coils()[:2]):
        raise SensorError("试运行前 Y1 和 Y2 必须都为 OFF")
    if sensor.read(0x0015)[0] != 1:
        raise SensorError("压力传感器单位须为 kPa，未执行继电器动作")
    _, baseline, _ = _pressure(sensor)
    timing = PressureMilestones(channel, baseline, timing_settings or TimingSettings.from_dict({}))
    if stop_at_zero and not timing.zero_measurement_valid:
        raise SensorError("排气前已在零压范围，无法测量放气到零压用时；Y2 未动作")

    name = "气泵" if channel == 1 else "排气阀"
    started_wall = dt.datetime.now().astimezone()
    started = None
    readings = []
    outcome = "completed"
    error_text = ""
    off_error = None
    off_at = None
    signals = tuple(item for item in
                    (signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None))
                    if item is not None)
    previous = {item: signal.getsignal(item) for item in signals}
    for item in signals:
        signal.signal(item, _stop_signal)
    print("%s 启动前压力 %.1f kPa；Y%d 将通电，另一通道保持 OFF。" %
          (name, baseline, channel), flush=True)
    print("时间                         运行秒  压力kPa  变化kPa  raw     OUT1  Y1/Y2")
    if channel == 2 and not timing.zero_measurement_valid:
        print("排气前没有低于零压容差的真空；本次零压用时将记为无效。", flush=True)
    if seconds == 0:
        print("持续运行中；%s。" %
              ("零压保持确认后自动关闭排气阀，也可按 Ctrl+C 停止" if stop_at_zero
               else "按 Ctrl+C 停止并关闭 " + name), flush=True)
    try:
        relay.set_channel(channel, True)
        started = clock()
        started_wall = dt.datetime.now().astimezone()
        print("Y%d 已读回 ON；开始监测压力。" % channel, flush=True)
        while True:
            sample_start = clock()
            raw, pressure, out1 = _pressure(sensor)
            coils = relay.read_coils()
            if not coils[channel - 1] or coils[2 - channel]:
                raise SensorError("继电器状态异常：测试通道未保持 ON 或另一通道意外 ON")
            readings.append(pressure)
            elapsed = clock() - started
            stamp = dt.datetime.now().astimezone().isoformat(timespec="milliseconds")
            print("%s  %6.1f  %7.1f  %+7.1f  0x%04X  %-4s  %s/%s" %
                  (stamp, elapsed, pressure, pressure - baseline, raw,
                   {0: "OFF", 1: "ON"}.get(out1, str(out1)),
                   "ON" if coils[0] else "OFF", "ON" if coils[1] else "OFF"), flush=True)
            for message in timing.feed(elapsed, pressure, raw):
                print("  计时：" + message, flush=True)
            if stop_at_stable and elapsed >= min_run_seconds and timing.time_to_stable_s is not None:
                print("抽气至少 %.1f 秒且稳定压力已确认，准备关闭 Y1。" % min_run_seconds, flush=True)
                break
            if stop_at_zero and timing.zero_confirmed_s is not None:
                print("已确认回到零压范围，准备关闭 Y2。", flush=True)
                break
            if seconds > 0 and elapsed >= seconds:
                if stop_at_zero:
                    outcome = "zero_timeout"
                elif stop_at_stable:
                    outcome = "stable_timeout"
                break
            sleep_for = max(0.0, interval - (clock() - sample_start))
            if seconds > 0:
                sleep_for = min(sleep_for, max(0.0, seconds - (clock() - started)))
            sleeper(sleep_for)
    except BaseException as exc:
        outcome = "interrupted" if isinstance(exc, KeyboardInterrupt) else "error"
        error_text = str(exc)
        raise
    finally:
        on_duration = round(clock() - started, 2) if started is not None else 0
        # Ignore repeated stop signals only while closing the energized channel.
        for item in signals:
            signal.signal(item, signal.SIG_IGN)
        try:
            for attempt in range(3):
                try:
                    relay.set_channel(channel, False)
                    off_at = clock()
                    off_error = None
                    print("Y%d 已读回 OFF；%s试运行结束。" % (channel, name), flush=True)
                    break
                except (SensorError, OSError) as exc:
                    off_error = exc
                    if attempt < 2:
                        time.sleep(0.1)
            else:
                outcome = "off_unconfirmed"
                print("紧急：Y%d 关闭未确认，请立即切断%s电源：%s" %
                      (channel, name, off_error), file=sys.stderr, flush=True)
            metrics = timing.summary()
            if channel == 1:
                if metrics["time_to_stable_s"] is None:
                    print("计时结果：本次未确认气泵稳定压力；可延长运行时间或调整 timing 判据。", flush=True)
                else:
                    print("计时结果：气泵启动后 %.2f 秒达到稳定压力 %.1f kPa。" %
                          (metrics["time_to_stable_s"], metrics["stable_pressure_kpa"]), flush=True)
            elif not metrics["zero_measurement_valid"]:
                print("计时结果：排气前无有效真空，无法计算到零压的时间。", flush=True)
            elif metrics["time_to_zero_confirmed_s"] is None:
                if metrics["time_to_zero_first_s"] is None:
                    print("计时结果：本次未进入零压范围。", flush=True)
                else:
                    print("计时结果：放气后 %.2f 秒首次进入零压范围，但未连续保持到确认时间。" %
                          metrics["time_to_zero_first_s"], flush=True)
            else:
                print("计时结果：放气后 %.2f 秒首次进入零压范围，%.2f 秒保持确认。" %
                      (metrics["time_to_zero_first_s"], metrics["time_to_zero_confirmed_s"]), flush=True)
            if records_path is not None:
                event = {
                    "time": started_wall.isoformat(timespec="seconds"),
                    "channel": channel,
                    "device": name,
                    "cycle_id": cycle_id,
                    "requested_seconds": seconds,
                    "elapsed_seconds": on_duration,
                    "baseline_kpa": baseline,
                    "min_kpa": min(readings) if readings else None,
                    "max_kpa": max(readings) if readings else None,
                    "last_kpa": readings[-1] if readings else None,
                    "samples": len(readings),
                    "result": outcome,
                    "off_confirmed": off_error is None,
                    "error": error_text or (str(off_error) if off_error else ""),
                }
                event.update(metrics)
                try:
                    with records_path.open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps(event, ensure_ascii=False) + "\n")
                except OSError as exc:
                    print("重要记录写入失败：%s" % exc, file=sys.stderr, flush=True)
        finally:
            for item, handler in previous.items():
                signal.signal(item, handler)
        if outcome == "off_unconfirmed":
            raise SensorError("Y%d 关闭未确认；请立即切断%s电源" % (channel, name)) from off_error
    if outcome == "stable_timeout":
        raise SensorError("气泵达到最长抽气时间仍未确认稳定压力；Y1 已读回 OFF")
    result = timing.summary()
    result["off_at_monotonic"] = off_at
    result["last_pressure_kpa"] = readings[-1] if readings else baseline
    return result


def monitor_natural_release(relay, sensor, release_started, max_seconds, interval,
                            records_path=None, timing_settings=None, cycle_id=None,
                            baseline_override=None, origin_label="停泵后", device_label="自然放气",
                            allow_no_vacuum=False,
                            clock=time.monotonic, sleeper=time.sleep):
    """Observe passive pressure recovery with Y1/Y2 OFF; never energize Y2."""
    if not math.isfinite(max_seconds) or max_seconds < 0:
        raise SensorError("自然放气最长时间须为非负有限数；0 表示等到零压或 Ctrl+C")
    if not math.isfinite(interval) or not 0.1 <= interval <= 10:
        raise SensorError("--interval 须在 0.1～10 秒")
    if any(relay.read_coils()[:2]):
        raise SensorError("自然放气前 Y1/Y2 必须均为 OFF")
    if sensor.read(0x0015)[0] != 1:
        raise SensorError("压力传感器单位须为 kPa")
    _, measured_baseline, _ = _pressure(sensor)
    baseline = measured_baseline if baseline_override is None else baseline_override
    timing = PressureMilestones(2, baseline, timing_settings or TimingSettings.from_dict({}),
                                zero_origin_label=origin_label,
                                confirm_zero_without_vacuum=allow_no_vacuum)
    if not timing.zero_measurement_valid and not allow_no_vacuum:
        raise SensorError("放气开始前已在零压范围，无法测量回零用时")
    started_wall = dt.datetime.now().astimezone()
    readings = []
    outcome = "completed"
    error_text = ""
    off_error = None
    signals = tuple(item for item in
                    (signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None))
                    if item is not None)
    previous = {item: signal.getsignal(item) for item in signals}
    for item in signals:
        signal.signal(item, _stop_signal)
    print("%s：Y1/Y2 均保持 OFF；%s开始计时，当前压力 %.1f kPa。" %
          (device_label, origin_label, measured_baseline), flush=True)
    if not timing.zero_measurement_valid:
        print("关闭输出时未测到有效负压；仍观察零压保持确认，本次回零用时无效。", flush=True)
    print("时间                         运行秒  压力kPa  raw     OUT1  Y1/Y2")
    if max_seconds == 0:
        print("持续显示到零压保持确认；若始终不回零，按 Ctrl+C 停止。", flush=True)
    try:
        while True:
            sample_start = clock()
            raw, pressure, out1 = _pressure(sensor)
            coils = relay.read_coils()
            if coils[0] or coils[1]:
                raise SensorError("自然放气期间 Y1/Y2 意外 ON")
            elapsed = clock() - release_started
            readings.append(pressure)
            stamp = dt.datetime.now().astimezone().isoformat(timespec="milliseconds")
            print("%s  %6.1f  %7.1f  0x%04X  %-4s  OFF/OFF" %
                  (stamp, elapsed, pressure, raw,
                   {0: "OFF", 1: "ON"}.get(out1, str(out1))), flush=True)
            for message in timing.feed(elapsed, pressure, raw):
                print("  计时：" + message, flush=True)
            if timing.zero_confirmed_s is not None:
                print("自然回零已确认，结束采样。", flush=True)
                break
            if max_seconds > 0 and elapsed >= max_seconds:
                outcome = "zero_timeout"
                break
            sleep_for = max(0.0, interval - (clock() - sample_start))
            if max_seconds > 0:
                sleep_for = min(sleep_for, max(0.0, max_seconds - (clock() - release_started)))
            sleeper(sleep_for)
    except BaseException as exc:
        outcome = "interrupted" if isinstance(exc, KeyboardInterrupt) else "error"
        error_text = str(exc)
        raise
    finally:
        for item in signals:
            signal.signal(item, signal.SIG_IGN)
        try:
            try:
                coils = relay.read_coils()
                for channel in (1, 2):
                    if coils[channel - 1]:
                        relay.set_channel(channel, False)
                if any(relay.read_coils()[:2]):
                    raise SensorError("Y1/Y2 关闭读回不符")
                print("Y1/Y2 已读回 OFF。", flush=True)
            except (SensorError, OSError) as exc:
                off_error = exc
                print("紧急：Y1/Y2 关闭未确认，请检查并切断负载电源：%s" % exc,
                      file=sys.stderr, flush=True)
            metrics = timing.summary()
            if not metrics["zero_measurement_valid"]:
                print("计时结果：零压确认完成；关闭输出时无有效负压，回零用时无效。" if
                      metrics["time_to_zero_confirmed_s"] is not None else
                      "计时结果：关闭输出时无有效负压，且未确认零压。", flush=True)
            elif metrics["time_to_zero_confirmed_s"] is None:
                print("计时结果：本次未确认自然回零。", flush=True)
            else:
                print("计时结果：%s %.2f 秒首次进入零压范围，%.2f 秒保持确认。" %
                      (origin_label, metrics["time_to_zero_first_s"],
                       metrics["time_to_zero_confirmed_s"]), flush=True)
            if records_path is not None:
                event = {
                    "time": started_wall.isoformat(timespec="seconds"),
                    "channel": None,
                    "device": device_label,
                    "cycle_id": cycle_id,
                    "requested_seconds": max_seconds,
                    "elapsed_seconds": round(clock() - release_started, 2),
                    "baseline_kpa": baseline,
                    "min_kpa": min(readings) if readings else None,
                    "max_kpa": max(readings) if readings else None,
                    "last_kpa": readings[-1] if readings else None,
                    "samples": len(readings),
                    "result": "off_unconfirmed" if off_error else outcome,
                    "off_confirmed": off_error is None,
                    "error": str(off_error) if off_error else error_text,
                }
                event.update(metrics)
                try:
                    with records_path.open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps(event, ensure_ascii=False) + "\n")
                except OSError as exc:
                    print("重要记录写入失败：%s" % exc, file=sys.stderr, flush=True)
        finally:
            for item, handler in previous.items():
                signal.signal(item, handler)
        if off_error is not None:
            raise SensorError("自然放气期间 Y1/Y2 关闭未确认；请检查负载电源") from off_error
    return timing.summary()


def run_single_test(relay, sensor, channel, seconds, release_max_seconds, interval,
                    records_path=None, timing_settings=None, cycle_id=None,
                    stop_at_zero=False, clock=time.monotonic, sleeper=time.sleep):
    """Run one output for the requested time, then watch both OFF until zero."""
    if not math.isfinite(release_max_seconds) or release_max_seconds < 0:
        raise SensorError("回零观察上限须为非负有限秒数；0 表示持续到零压或 Ctrl+C")
    phase = run_actuator_test(
        relay, sensor, channel, seconds, interval, records_path=records_path,
        timing_settings=timing_settings, cycle_id=cycle_id, stop_at_zero=stop_at_zero,
        clock=clock, sleeper=sleeper)
    print("Y%d 已确认 OFF；继续观察压力直到零压确认。" % channel, flush=True)
    release = monitor_natural_release(
        relay, sensor, phase["off_at_monotonic"], release_max_seconds, interval,
        records_path=records_path, timing_settings=timing_settings, cycle_id=cycle_id,
        baseline_override=phase["last_pressure_kpa"],
        origin_label="Y%d 关闭后" % channel,
        device_label="气泵关闭后回压" if channel == 1 else "排气阀关闭后回压",
        allow_no_vacuum=True, clock=clock, sleeper=sleeper)
    if release["time_to_zero_confirmed_s"] is None:
        raise SensorError("输出关闭后尚未确认零压；Y1/Y2 已读回 OFF")
    return release


def run_pump_loop(relay, sensor, cycles, min_pump_seconds, max_pump_seconds,
                  release_max_seconds, interval, timing_settings=None,
                  clock=time.monotonic, sleeper=time.sleep):
    """Repeat Y1-only pumping and passive return to zero; summarize each cycle."""
    if not isinstance(cycles, int) or not 1 <= cycles <= 100:
        raise SensorError("循环次数须为 1～100 的整数")
    if not all(math.isfinite(value) for value in
               (min_pump_seconds, max_pump_seconds, release_max_seconds, interval)):
        raise SensorError("循环测试时间参数须为有限数")
    if min_pump_seconds < 0 or max_pump_seconds <= 0 or min_pump_seconds > max_pump_seconds:
        raise SensorError("抽气最短时间须为非负数且不超过最长时间")
    if release_max_seconds <= 0:
        raise SensorError("自然回零最长时间须大于 0")
    if not 0.1 <= interval <= 10:
        raise SensorError("--interval 须在 0.1～10 秒")
    settings = timing_settings or TimingSettings.from_dict({})
    results = []
    print("气泵独立循环：%d 次；Y2 全程 OFF；每次 Y1 至少 %.1f 秒、最长 %.1f 秒，稳定后关泵并自然回零（上限 %.1f 秒）。" %
          (cycles, min_pump_seconds, max_pump_seconds, release_max_seconds), flush=True)
    try:
        for index in range(1, cycles + 1):
            print("\n===== 第 %d/%d 次 =====" % (index, cycles), flush=True)
            pump = run_actuator_test(
                relay, sensor, 1, max_pump_seconds, interval,
                timing_settings=settings, stop_at_stable=True,
                min_run_seconds=min_pump_seconds, clock=clock, sleeper=sleeper)
            print("Y1 已确认 OFF；观察自然放气回零。", flush=True)
            release = monitor_natural_release(
                relay, sensor, pump["off_at_monotonic"], release_max_seconds, interval,
                timing_settings=settings, baseline_override=pump["last_pressure_kpa"],
                origin_label="Y1 关闭后", device_label="自然放气",
                clock=clock, sleeper=sleeper)
            if release["time_to_zero_confirmed_s"] is None:
                raise SensorError("第 %d 次自然放气超时，未确认回零；停止后续循环" % index)
            result = (index, pump["time_to_stable_s"], pump["stable_pressure_kpa"],
                      release["time_to_zero_first_s"], release["time_to_zero_confirmed_s"])
            results.append(result)
            print("第 %d 次结果：抽气 %.2f 秒稳定于 %.1f kPa；关泵后 %.2f 秒首次进入零压范围，%.2f 秒保持确认。" %
                  result, flush=True)
    finally:
        print("\n===== 循环汇总：完成 %d/%d 次 =====" % (len(results), cycles), flush=True)
        print("次数  稳定用时(s)  稳定压力(kPa)  首次回零(s)  回零确认(s)", flush=True)
        for result in results:
            print("%3d  %11.2f  %13.1f  %11.2f  %11.2f" % result, flush=True)
    return results


def run_cycle_test(relay, sensor, pump_seconds, vent_max_seconds, interval,
                   records_path=None, timing_settings=None, cycle_id=None,
                   release_mode="valve", clock=time.monotonic, sleeper=time.sleep):
    """Pump, verify Y1 OFF, then actively or naturally release until zero."""
    if pump_seconds <= 0 or not math.isfinite(pump_seconds):
        raise SensorError("连续测试的气泵运行时间须大于 0")
    if vent_max_seconds < 0 or not math.isfinite(vent_max_seconds):
        raise SensorError("排气最长时间须为非负有限数；0 表示等到零压或 Ctrl+C")
    if release_mode not in ("valve", "natural"):
        raise SensorError("连续测试放气方式须为 valve 或 natural")
    print("连续测试：气泵运行 %.1f 秒 → 关闭 Y1 → %s → 零压确认。" %
          (pump_seconds, "打开 Y2 放气" if release_mode == "valve" else "Y2 保持 OFF，自然放气"), flush=True)
    pump_result = run_actuator_test(relay, sensor, 1, pump_seconds, interval, records_path,
                                    timing_settings, cycle_id=cycle_id, clock=clock, sleeper=sleeper)
    print("Y1 已确认 OFF；开始%s阶段。" %
          ("排气" if release_mode == "valve" else "自然放气"), flush=True)
    if release_mode == "valve":
        vent_result = run_actuator_test(relay, sensor, 2, vent_max_seconds, interval,
                                        records_path, timing_settings, stop_at_zero=True,
                                        cycle_id=cycle_id, clock=clock, sleeper=sleeper)
    else:
        vent_result = monitor_natural_release(
            relay, sensor, pump_result["off_at_monotonic"], vent_max_seconds, interval,
            records_path, timing_settings, cycle_id=cycle_id, clock=clock, sleeper=sleeper)
    if vent_result["time_to_zero_confirmed_s"] is None:
        raise SensorError("放气阶段已停止，但尚未确认零压；Y1/Y2 已读回 OFF")
    return vent_result


def run_overlap_test(relay, sensor, pump_seconds, release_max_seconds, interval,
                     records_path=None, timing_settings=None, cycle_id=None,
                     clock=time.monotonic, sleeper=time.sleep):
    """Energize Y2 then Y1 together; turn both OFF and watch pressure return to zero."""
    if not math.isfinite(pump_seconds) or pump_seconds <= 0:
        raise SensorError("两路同时通电测试的气泵时间须大于 0")
    if not math.isfinite(release_max_seconds) or release_max_seconds < 0:
        raise SensorError("回零观察上限须为非负有限秒数")
    if not math.isfinite(interval) or not 0.1 <= interval <= 10:
        raise SensorError("--interval 须在 0.1～10 秒")
    identity = relay.read_identity()
    if identity["address_register"] != relay.config.slave or identity["baud_register"] != relay.config.baud:
        raise SensorError("继电器站号/波特率寄存器与当前通讯配置不符")
    if any(mode != 0 for mode in identity["modes"][:2]):
        raise SensorError("Y1/Y2 必须为普通模式 0")
    if any(relay.read_coils()[:2]):
        raise SensorError("试运行前 Y1 和 Y2 必须都为 OFF")
    if sensor.read(0x0015)[0] != 1:
        raise SensorError("压力传感器单位须为 kPa，未执行继电器动作")
    _, baseline, _ = _pressure(sensor)
    settings = timing_settings or TimingSettings.from_dict({})
    timing = PressureMilestones(1, baseline, settings)
    started_wall = dt.datetime.now().astimezone()
    started = None
    release_started = None
    readings = []
    last_pressure = baseline
    outcome = "completed"
    error_text = ""
    off_errors = []
    signals = tuple(item for item in
                    (signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None))
                    if item is not None)
    previous = {item: signal.getsignal(item) for item in signals}
    for item in signals:
        signal.signal(item, _stop_signal)
    print("同时通电试验：先 Y2 ON，再 Y1 ON；抽气结束先关 Y1，再关 Y2。", flush=True)
    print("阀通电后的实际气路状态需由压力变化和实物确认。", flush=True)
    print("时间                         运行秒  压力kPa  变化kPa  raw     OUT1  Y1/Y2")
    try:
        relay.set_channel(2, True)
        print("Y2 已读回 ON。", flush=True)
        relay.set_channel(1, True)
        started = clock()
        started_wall = dt.datetime.now().astimezone()
        print("Y1 已读回 ON；Y1/Y2 同时通电，开始计时。", flush=True)
        while True:
            sample_start = clock()
            raw, pressure, out1 = _pressure(sensor)
            coils = relay.read_coils()
            if not coils[0] or not coils[1]:
                raise SensorError("同时通电期间 Y1/Y2 线圈状态不符")
            last_pressure = pressure
            readings.append(pressure)
            elapsed = clock() - started
            stamp = dt.datetime.now().astimezone().isoformat(timespec="milliseconds")
            print("%s  %6.1f  %7.1f  %+7.1f  0x%04X  %-4s  ON/ON" %
                  (stamp, elapsed, pressure, pressure - baseline, raw,
                   {0: "OFF", 1: "ON"}.get(out1, str(out1))), flush=True)
            for message in timing.feed(elapsed, pressure, raw):
                print("  计时：" + message, flush=True)
            if elapsed >= pump_seconds:
                break
            sleeper(min(max(0.0, interval - (clock() - sample_start)),
                        max(0.0, pump_seconds - (clock() - started))))
    except BaseException as exc:
        outcome = "interrupted" if isinstance(exc, KeyboardInterrupt) else "error"
        error_text = str(exc)
        raise
    finally:
        on_duration = round(clock() - started, 2) if started is not None else 0
        for item in signals:
            signal.signal(item, signal.SIG_IGN)
        try:
            for channel in (1, 2):
                last_error = None
                for attempt in range(3):
                    try:
                        relay.set_channel(channel, False)
                        if channel == 2:
                            release_started = clock()
                        print("Y%d 已读回 OFF。" % channel, flush=True)
                        last_error = None
                        break
                    except (SensorError, OSError) as exc:
                        last_error = exc
                        if attempt < 2:
                            time.sleep(0.1)
                if last_error is not None:
                    off_errors.append("Y%d: %s" % (channel, last_error))
            try:
                if any(relay.read_coils()[:2]):
                    off_errors.append("Y1/Y2 最终读回仍有 ON")
            except (SensorError, OSError) as exc:
                off_errors.append("最终状态无法读取: %s" % exc)
            if off_errors:
                outcome = "off_unconfirmed"
                print("紧急：两路关闭未确认，请立即切断负载电源：" + "; ".join(off_errors),
                      file=sys.stderr, flush=True)
            metrics = timing.summary()
            if metrics["time_to_stable_s"] is None:
                print("计时结果：本次未确认稳定压力。", flush=True)
            else:
                print("计时结果：两路同时通电后 %.2f 秒达到稳定压力 %.1f kPa。" %
                      (metrics["time_to_stable_s"], metrics["stable_pressure_kpa"]), flush=True)
            if records_path is not None:
                event = {
                    "time": started_wall.isoformat(timespec="seconds"),
                    "channel": [1, 2],
                    "device": "气泵与电磁阀同时通电",
                    "cycle_id": cycle_id,
                    "requested_seconds": pump_seconds,
                    "elapsed_seconds": on_duration,
                    "baseline_kpa": baseline,
                    "min_kpa": min(readings) if readings else None,
                    "max_kpa": max(readings) if readings else None,
                    "last_kpa": readings[-1] if readings else None,
                    "samples": len(readings),
                    "result": outcome,
                    "off_confirmed": not off_errors,
                    "error": "; ".join(off_errors) if off_errors else error_text,
                }
                event.update(metrics)
                try:
                    with records_path.open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps(event, ensure_ascii=False) + "\n")
                except OSError as exc:
                    print("重要记录写入失败：%s" % exc, file=sys.stderr, flush=True)
        finally:
            for item, handler in previous.items():
                signal.signal(item, handler)
        if off_errors:
            raise SensorError("Y1/Y2 关闭未确认；请立即切断负载电源")
    print("Y1/Y2 均已关闭；继续观察回压。", flush=True)
    result = monitor_natural_release(
        relay, sensor, release_started, release_max_seconds, interval,
        records_path=records_path, timing_settings=settings, cycle_id=cycle_id,
        baseline_override=last_pressure, origin_label="两路断电后",
        device_label="常开阀断电后回压", clock=clock, sleeper=sleeper)
    if result["time_to_zero_confirmed_s"] is None:
        raise SensorError("两路断电后尚未确认零压；Y1/Y2 已读回 OFF")
    return result
