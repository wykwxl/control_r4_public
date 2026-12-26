# 功能与用途：实现人工逐步推进的吸盘交接试验，保持当前排气阀直到下一次明确命令。
"""Manually advanced overlapping gait with one vent held ON between commands."""
import datetime as dt
from dataclasses import replace
import json
import math
import sys
import time

from .protocol import SensorError, signed_u16
from .timing_metrics import PressureMilestones, TimingSettings

ORDER = (4, 8, 12, 16)


def _pressures(sensors):
    return {slave: signed_u16(sensors[slave].read_pressure_raw()) / 10
            for slave in ORDER}


def _pump_set(coils, cups):
    return {slave for slave in ORDER
            if coils[cups[slave]["pump_channel"] - 1]}


def _vent_set(coils, cups):
    return {slave for slave in ORDER
            if coils[cups[slave]["vent_channel"] - 1]}


def _observe_transition(sensors, pump_slave, vent_slave, pump_baseline,
                        vent_baseline, pump_started, vent_started, settings,
                        support_kpa, max_seconds, interval, clock, sleeper):
    """Measure both actions after the relay writes; leave their outputs as set."""
    pump_settings = (replace(
        settings,
        pump_min_drop_kpa=max(settings.pump_min_drop_kpa,
                              pump_baseline - support_kpa))
                     if pump_slave is not None else None)
    pump_metric = (PressureMilestones(1, pump_baseline, pump_settings)
                   if pump_slave is not None else None)
    vent_metric = (PressureMilestones(2, vent_baseline, settings,
                                    zero_origin_label="阀通电后",
                                    confirm_zero_without_vacuum=True)
                   if vent_slave is not None else None)
    pressures = {}
    observation_started = clock()
    while True:
        sample_started = clock()
        labels = []
        for slave, metric, origin in ((pump_slave, pump_metric, pump_started),
                                      (vent_slave, vent_metric, vent_started)):
            if metric is None:
                continue
            raw = sensors[slave].read_pressure_raw()
            pressure = signed_u16(raw) / 10
            pressures[slave] = pressure
            elapsed = clock() - origin
            labels.append("ID%d=%.1f kPa (%.2fs)" % (slave, pressure, elapsed))
            for message in metric.feed(elapsed, pressure, raw):
                print("ID%d %s" % (slave, message), flush=True)
        print("换步采样 " + "；".join(labels), flush=True)
        if ((pump_metric is None or pump_metric.time_to_stable_s is not None) and
                (vent_metric is None or vent_metric.zero_confirmed_s is not None)):
            break
        if clock() - observation_started >= max_seconds:
            print("观察达到 %.1f 秒上限；未确认的指标记为 null，泵阀保持当前状态。" %
                  max_seconds, flush=True)
            break
        sleeper(max(0, interval - (clock() - sample_started)))
    pump = pump_metric.summary() if pump_metric is not None else None
    vent = vent_metric.summary() if vent_metric is not None else None
    if pump is not None:
        if pump["time_to_stable_s"] is None:
            print("ID%d 抽气稳压：未在观察时间内确认。" % pump_slave, flush=True)
        else:
            print("ID%d 抽气稳压：泵启动后 %.2f 秒，稳定压力 %.1f kPa。" %
                  (pump_slave, pump["time_to_stable_s"],
                   pump["stable_pressure_kpa"]), flush=True)
    if vent is not None:
        if not vent["zero_measurement_valid"]:
            print("ID%d 放气回零：放气前无有效负压，用时无效。" % vent_slave,
                  flush=True)
        elif vent["time_to_zero_confirmed_s"] is None:
            print("ID%d 放气回零：未在观察时间内确认。" % vent_slave, flush=True)
        else:
            print("ID%d 放气回零：阀通电后 %.2f 秒首次进入零压范围，%.2f 秒保持确认。" %
                  (vent_slave, vent["time_to_zero_first_s"],
                   vent["time_to_zero_confirmed_s"]), flush=True)
    return {"pump_id": pump_slave, "pump": pump,
            "vent_id": vent_slave, "vent": vent,
            "observation_seconds": round(clock() - observation_started, 2)}


def run_gait_step(relay, sensors, cups, step, support_kpa=-20.0,
                  support_max_seconds=30.0, interval=0.3,
                  measure_max_seconds=30.0, timing_settings=None,
                  records_path=None, clock=time.monotonic,
                  sleeper=time.sleep):
    """Leave the released cup vented until the next explicit command."""
    if step not in (*ORDER, "finish", "status", "stop"):
        raise SensorError("步进目标须为 4、8、12、16、finish、status 或 stop")
    if (not all(math.isfinite(value) for value in
                (support_kpa, support_max_seconds, interval,
                 measure_max_seconds)) or
            not -100 <= support_kpa < 0 or support_max_seconds <= 0 or
            measure_max_seconds <= 0 or not 0.1 <= interval <= 10):
        raise SensorError("支撑门槛或采样时间参数无效")
    settings = timing_settings or TimingSettings.from_dict({})
    if set(sensors) != set(ORDER) or set(cups) != set(ORDER):
        raise SensorError("四只传感器或吸盘映射不完整")
    for slave in ORDER:
        cup = cups[slave]
        if (cup["sensor_slave"] != slave or
                cup["pump_channel"] != slave // 4 or
                cup["vent_channel"] != slave // 4 + 4 or
                (cup["pump_contact"], cup["vent_contact"]) != ("NO", "NO") or
                sensors[slave].slave != slave):
            raise SensorError("ID%d 泵阀映射与当前接线不符" % slave)

    identity = relay.read_identity()
    if identity["address"] != relay.config.slave or identity["baud"] != relay.config.baud:
        raise SensorError("继电器身份读回不符，未切换输出")
    coils = relay.read_coils()
    if len(coils) != 8:
        raise SensorError("八路继电器状态读回不完整")
    if step == "stop":
        for channel in (*range(5, 9), *range(1, 5)):
            relay.set_channel(channel, False)
        print("CH1～8 全部 OFF；只在机器人已有其他支撑时执行。", flush=True)
        return {"result": "stopped"}

    pressures = _pressures(sensors)
    if step == "status":
        for slave in ORDER:
            cup = cups[slave]
            print("ID%d %.1f kPa；泵 CH%d %s；阀 CH%d %s" %
                  (slave, pressures[slave], cup["pump_channel"],
                   "ON" if coils[cup["pump_channel"] - 1] else "OFF",
                   cup["vent_channel"],
                   "ON" if coils[cup["vent_channel"] - 1] else "OFF"))
        return {"result": "status", "pressures": pressures}
    for slave in ORDER:
        if sensors[slave].read(0x0015)[0] != 1:
            raise SensorError("ID%d 单位不是 kPa，未切换输出" % slave)

    active_pumps = _pump_set(coils, cups)
    active_vents = _vent_set(coils, cups)
    if step == 4:
        if active_vents or active_pumps not in (set(), {8, 12, 16}, set(ORDER)):
            raise SensorError("首步继电器状态不符，先运行 gait status")
    else:
        previous_slave = ORDER[ORDER.index(step) - 1] if step in ORDER else 16
        expected = set(ORDER) - {previous_slave}
        if active_pumps != expected or active_vents != {previous_slave}:
            raise SensorError("步进状态不符：应为 ID%d 阀 ON、泵 OFF，其余三泵 ON；先运行 gait status" %
                              previous_slave)

    started_wall = dt.datetime.now().astimezone()
    result = "error"
    writes_started = False
    measurement = None
    try:
        if step == 4:
            for slave in (8, 12, 16):
                if slave not in active_pumps:
                    writes_started = True
                    relay.set_channel(cups[slave]["pump_channel"], True)
            stable_from = None
            wait_started = clock()
            while True:
                sample_started = clock()
                pressures = _pressures(sensors)
                coils = relay.read_coils()
                if (len(coils) != 8 or
                        not {8, 12, 16}.issubset(_pump_set(coils, cups)) or
                        _vent_set(coils, cups)):
                    raise SensorError("初始三只支撑泵状态异常")
                print("初始支撑 ID8=%.1f ID12=%.1f ID16=%.1f kPa" %
                      (pressures[8], pressures[12], pressures[16]), flush=True)
                if all(pressures[slave] <= support_kpa for slave in (8, 12, 16)):
                    if stable_from is None:
                        stable_from = clock()
                    if clock() - stable_from >= 1.0:
                        break
                else:
                    stable_from = None
                if clock() - wait_started >= support_max_seconds:
                    raise SensorError("初始三杯未达到 %.1f kPa；ID4 阀保持 OFF" % support_kpa)
                sleeper(max(0, interval - (clock() - sample_started)))
            writes_started = True
            relay.set_channel(cups[4]["pump_channel"], False)
            vent_baseline = pressures[4]
            relay.set_channel(cups[4]["vent_channel"], True)
            vent_started = clock()
            pump_slave = None
            pump_baseline = pump_started = None
            current_vent = 4
        else:
            # The existing two supporting cups are checked; the newly attached
            # cup is deliberately not awaited before the next cup is vented.
            target = step if step in ORDER else None
            established = set(ORDER) - {previous_slave}
            if target is not None:
                established.remove(target)
            if any(pressures[slave] > support_kpa for slave in established):
                raise SensorError("既有支撑杯未达到 %.1f kPa，未切换下一腿" % support_kpa)
            writes_started = True
            relay.set_channel(cups[previous_slave]["vent_channel"], False)
            pump_baseline = pressures[previous_slave]
            relay.set_channel(cups[previous_slave]["pump_channel"], True)
            pump_started = clock()
            pump_slave = previous_slave
            if step == "finish":
                vent_baseline = vent_started = None
                current_vent = None
            else:
                relay.set_channel(cups[step]["pump_channel"], False)
                vent_baseline = pressures[step]
                relay.set_channel(cups[step]["vent_channel"], True)
                vent_started = clock()
                current_vent = step

        final_coils = relay.read_coils()
        final_pumps = set(ORDER) if step == "finish" else set(ORDER) - {step}
        final_vents = set() if step == "finish" else {step}
        if (len(final_coils) != 8 or _pump_set(final_coils, cups) != final_pumps or
                _vent_set(final_coils, cups) != final_vents):
            raise SensorError("切换后继电器读回与目标不符，请运行 gait status")
        measurement = _observe_transition(
            sensors, pump_slave, current_vent, pump_baseline, vent_baseline,
            pump_started, vent_started, settings, support_kpa,
            measure_max_seconds, interval, clock, sleeper)
        pressures = _pressures(sensors)
        result = "completed"
        if current_vent is None:
            print("ID16 阀 OFF、泵 ON；四泵保持抽气。", flush=True)
        else:
            next_step = ORDER[ORDER.index(current_vent) + 1] if current_vent != 16 else "finish"
            print("ID%d 阀持续 ON、泵 OFF；其余三泵 ON。移动腿后运行 gait %s 才会关闭此阀。" %
                  (current_vent, next_step), flush=True)
        print("当前压力 " + " ".join("ID%d=%.1f" % (slave, pressures[slave])
                                    for slave in ORDER) + " kPa", flush=True)
        return {"result": result, "pressures": pressures,
                "active_vent": current_vent, "measurement": measurement}
    finally:
        if writes_started and result != "completed":
            print("换步未完成；输出可能停在中间状态。不要直接执行下一步，先运行 gait status 核对。",
                  file=sys.stderr, flush=True)
        if records_path is not None:
            event = {"time": started_wall.isoformat(timespec="seconds"),
                     "step": step, "result": result,
                     "support_kpa": support_kpa,
                     "pressures_kpa": pressures,
                     "valve_held_on": step if result == "completed" and step in ORDER else None,
                     "measurement": measurement}
            try:
                with records_path.open("a", encoding="utf-8") as handle:
                    handle.write(json.dumps(event, ensure_ascii=False) + "\n")
            except OSError as exc:
                print("重要记录写入失败：%s" % exc, file=sys.stderr, flush=True)
