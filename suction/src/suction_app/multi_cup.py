# 功能与用途：在共享传感器总线和八路继电器上执行四杯人工抽排气循环试验。
"""Four-cup manual cycle on one sensor bus and one eight-channel relay."""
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


def run_all_cups(relay, sensors, cups, pump_seconds, hold_seconds,
                 release_max_seconds, interval, timing_settings=None,
                 records_path=None, clock=time.monotonic, sleeper=time.sleep):
    """Pump four cups together, stop all pumps, then vent each until zero."""
    values = (pump_seconds, hold_seconds, release_max_seconds, interval)
    if not all(math.isfinite(value) for value in values):
        raise SensorError("测试时间须为有限数")
    if pump_seconds <= 0 or hold_seconds < 0 or release_max_seconds <= 0:
        raise SensorError("抽气和放气上限须大于零，保压时间不得为负")
    if not 0.1 <= interval <= 10:
        raise SensorError("采样间隔须在 0.1～10 秒")
    if (len(cups) != 4 or {cup["cup"] for cup in cups} != {1, 2, 3, 4} or
            set(sensors) != {1, 2, 3, 4}):
        raise SensorError("同时测试要求四个吸盘及四个传感器齐全")
    cups = sorted(cups, key=lambda cup: cup["cup"])
    for cup in cups:
        number = cup["cup"]
        if (cup["sensor_slave"] != number * 4 or
                cup["pump_channel"] != number or
                cup["vent_channel"] != number + 4 or
                (cup["pump_contact"], cup["vent_contact"]) != ("NO", "NO") or
                sensors[number].slave != cup["sensor_slave"]):
            raise SensorError("吸盘 %d 的传感器或继电器映射与当前接线不符" % number)

    identity = relay.read_identity()
    if identity["address"] != relay.config.slave or identity["baud"] != relay.config.baud:
        raise SensorError("继电器地址或波特率读回不符，未切换输出")
    coils = relay.read_coils()
    if len(coils) != 8 or any(coils):
        raise SensorError("同时测试前 CH1～CH8 必须全部为 OFF，未切换输出")

    settings = timing_settings or TimingSettings.from_dict({})
    state = {}
    for cup in cups:
        number = cup["cup"]
        sensor = sensors[number]
        try:
            unit = sensor.read(0x0015)[0]
            baseline = signed_u16(sensor.read_pressure_raw()) / 10
        except (SensorError, OSError) as exc:
            raise SensorError("传感器 ID %d 读数预检失败，未切换任何泵阀：%s" %
                              (cup["sensor_slave"], exc)) from exc
        if unit != 1:
            raise SensorError("传感器 ID %d 单位不是 kPa，未切换任何泵阀" % cup["sensor_slave"])
        state[number] = {
            "baseline": baseline,
            "last": baseline,
            "pump_timing": PressureMilestones(1, baseline, settings),
            "pump_on_at": None,
            "pump_off_at": None,
            "release_timing": None,
            "release_on_at": None,
            "result": "error",
        }

    started_wall = dt.datetime.now().astimezone()
    result = "error"
    cleanup_errors = []
    signals = tuple(item for item in
                    (signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None))
                    if item is not None)
    previous = {item: signal.getsignal(item) for item in signals}
    for item in signals:
        signal.signal(item, _stop_signal)
    print("四吸盘同时测试：泵 CH1～4、阀 CH5～8 均接 COM+NO；基线 " +
          " ".join("杯%d=%.1f" % (cup["cup"], state[cup["cup"]]["baseline"])
                   for cup in cups) + " kPa。", flush=True)
    try:
        for cup in cups:
            relay.set_channel(cup["vent_channel"], False)
        for cup in cups:
            relay.set_channel(cup["pump_channel"], True)
            state[cup["cup"]]["pump_on_at"] = clock()
        pump_phase_started = clock()
        print("CH1～4 ON，CH5～8 OFF：四泵抽气、四阀关闭。", flush=True)

        while True:
            sample_started = clock()
            for cup in cups:
                number = cup["cup"]
                raw = sensors[number].read_pressure_raw()
                pressure = signed_u16(raw) / 10
                state[number]["last"] = pressure
                elapsed = clock() - state[number]["pump_on_at"]
                for message in state[number]["pump_timing"].feed(elapsed, pressure, raw):
                    print("  杯%d 计时：%s" % (number, message), flush=True)
            coils = relay.read_coils()
            if len(coils) != 8 or not all(coils[:4]) or any(coils[4:]):
                raise SensorError("抽气时八路继电器读回与目标不符")
            elapsed = clock() - pump_phase_started
            print("抽气 %.2fs | %s kPa" %
                  (elapsed, " ".join("杯%d=%.1f" % (cup["cup"], state[cup["cup"]]["last"])
                                     for cup in cups)), flush=True)
            if elapsed >= pump_seconds:
                break
            sleeper(min(max(0, interval - (clock() - sample_started)),
                        max(0, pump_seconds - (clock() - pump_phase_started))))

        for cup in cups:
            relay.set_channel(cup["pump_channel"], False)
            state[cup["cup"]]["pump_off_at"] = clock()
        print("CH1～4 全部 OFF：四泵已停；四阀仍关闭。", flush=True)

        hold_started = clock()
        while hold_seconds > 0 and clock() - hold_started < hold_seconds:
            sample_started = clock()
            for cup in cups:
                number = cup["cup"]
                state[number]["last"] = signed_u16(sensors[number].read_pressure_raw()) / 10
            coils = relay.read_coils()
            if len(coils) != 8 or any(coils):
                raise SensorError("保压时八路继电器读回与目标不符")
            print("保压 %.2fs | %s kPa" %
                  (clock() - hold_started,
                   " ".join("杯%d=%.1f" % (cup["cup"], state[cup["cup"]]["last"])
                            for cup in cups)), flush=True)
            sleeper(min(max(0, interval - (clock() - sample_started)),
                        max(0, hold_seconds - (clock() - hold_started))))

        for cup in cups:
            number = cup["cup"]
            state[number]["release_timing"] = PressureMilestones(
                2, state[number]["last"], settings, zero_origin_label="阀通电后",
                confirm_zero_without_vacuum=True)
            if not state[number]["release_timing"].zero_measurement_valid:
                print("杯%d 放气前无有效负压；回零用时无效。" % number, flush=True)
            relay.set_channel(cup["vent_channel"], True)
            state[number]["release_on_at"] = clock()
        print("CH5～8 ON：四阀通电放气，四泵保持 OFF。", flush=True)

        pending = {1, 2, 3, 4}
        while pending:
            sample_started = clock()
            for cup in cups:
                number = cup["cup"]
                if number not in pending:
                    continue
                raw = sensors[number].read_pressure_raw()
                pressure = signed_u16(raw) / 10
                state[number]["last"] = pressure
                elapsed = clock() - state[number]["release_on_at"]
                timing = state[number]["release_timing"]
                for message in timing.feed(elapsed, pressure, raw):
                    print("  杯%d 计时：%s" % (number, message), flush=True)
                if timing.zero_confirmed_s is not None:
                    relay.set_channel(cup["vent_channel"], False)
                    state[number]["result"] = (
                        "completed" if timing.zero_measurement_valid else "no_vacuum")
                    pending.remove(number)
                    print("杯%d 已回零，CH%d OFF，阀断电关闭。" %
                          (number, cup["vent_channel"]), flush=True)
                elif elapsed >= release_max_seconds:
                    state[number]["result"] = "zero_timeout"
                    result = "zero_timeout"
                    raise SensorError("杯%d 放气超过 %.1f 秒，未确认回零" %
                                      (number, release_max_seconds))
            coils = relay.read_coils()
            if len(coils) != 8 or any(coils[:4]) or any(
                    coils[number + 3] != (number in pending) for number in range(1, 5)):
                raise SensorError("放气时八路继电器读回与目标不符")
            print("放气 | " + " ".join(
                "杯%d=%.1f%s" % (cup["cup"], state[cup["cup"]]["last"],
                                  "(已回零)" if cup["cup"] not in pending else "")
                for cup in cups) + " kPa", flush=True)
            if pending:
                sleeper(max(0, interval - (clock() - sample_started)))

        result = "completed" if all(state[number]["result"] == "completed"
                                    for number in range(1, 5)) else "no_vacuum"
        return {"result": result,
                "cups": {number: {
                    "pump": state[number]["pump_timing"].summary(),
                    "release": state[number]["release_timing"].summary(),
                    "result": state[number]["result"],
                } for number in range(1, 5)}}
    finally:
        for item in signals:
            signal.signal(item, signal.SIG_IGN)
        try:
            for channel in range(1, 9):
                last_error = None
                for attempt in range(3):
                    try:
                        relay.set_channel(channel, False)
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
                    "type": "four_cup_cycle", "result": result,
                    "requested_pump_seconds": pump_seconds,
                    "cleanup_errors": cleanup_errors,
                    "cups": [{
                        "cup": cup["cup"], "sensor_slave": cup["sensor_slave"],
                        "pump_channel": cup["pump_channel"],
                        "valve_channel": cup["vent_channel"],
                        "baseline_kpa": state[cup["cup"]]["baseline"],
                        "last_kpa": state[cup["cup"]]["last"],
                        "actual_pump_seconds": round(
                            state[cup["cup"]]["pump_off_at"] -
                            state[cup["cup"]]["pump_on_at"], 2)
                        if state[cup["cup"]]["pump_off_at"] is not None and
                        state[cup["cup"]]["pump_on_at"] is not None else None,
                        "pump_metrics": state[cup["cup"]]["pump_timing"].summary(),
                        "release_metrics": state[cup["cup"]]["release_timing"].summary()
                        if state[cup["cup"]]["release_timing"] is not None else None,
                        "result": state[cup["cup"]]["result"],
                    } for cup in cups],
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
            print("紧急：以下继电器 OFF 未确认，请切断相应负载电源：" +
                  "; ".join(cleanup_errors), file=sys.stderr, flush=True)
            raise SensorError("四吸盘测试最终继电器状态未确认")
        if result not in ("completed", "no_vacuum"):
            print("四吸盘测试异常结束：已尝试将 CH1～CH8 全部 OFF；压力未必回零。",
                  file=sys.stderr, flush=True)
