# 功能与用途：原吸盘工具命令入口，组织传感器配置、继电器维护、抽排气及相关手动试验。
"""Command-line application for suction-v1."""
import argparse
from dataclasses import replace
import datetime as dt
import os
from pathlib import Path
import shlex
import sys

from .config import load_config
from .actuator_test import run_cycle_test, run_overlap_test, run_pump_loop, run_single_test
from .control_runtime import PressureControlRuntime
from .controller import SuctionController
from .four_cup import run_cup_cycle, selected_cup
from .gait_overlap import run_gait_step
from .isolated_actuator import run_isolated_actuator
from .multi_cup import run_all_cups
from .paths import ProjectPaths
from .protocol import SensorError
from .relay import FourChannelRelay, RelayConfig
from .waveshare_relay import WaveshareEightRelay, WaveshareEightRelayProbe
from .runtime_log import RuntimeLog
from .sensor import JC101Sensor
from .suction_logic import ControlSettings
from .transport import LinuxRS485Transport
from .timing_metrics import TimingSettings


TEST_ALIASES = {"p": "pump-test", "v": "valve-test", "c": "cycle-test",
                "n": "natural-cycle-test", "o": "overlap-test"}


def build_parser(config):
    parser = argparse.ArgumentParser(description="TQ3588 / JC-101 PNP 压力监控与模式控制")
    parser.add_argument("--project-root", default=str(config.root), help=argparse.SUPPRESS)
    parser.add_argument("--port", default=config.sensor.port)
    parser.add_argument("--baud", type=int, choices=[9600, 19200, 38400, 115200], default=config.sensor.baud)
    parser.add_argument("--slave", type=int, default=config.sensor.slave)
    parser.add_argument("--timeout", type=float, default=config.sensor.timeout)
    parser.add_argument("--verbose", action="store_true", help="显示原始 TX/RX 帧")
    parser.add_argument("--log", action="store_true", help="为本次命令强制保存完整运行日志")
    parser.add_argument("--rs485-rts", choices=["high", "low"], help="仅在确认电路极性后使用")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("doctor", help="检查项目配置、目录和串口节点，不发送报文")
    sub.add_parser("probe", help="读取一次压力并验证通信")
    sub.add_parser("status", help="读取传感器配置、压力和 OUT1")
    monitor = sub.add_parser("monitor", help="持续监控；默认只显示，重要测试可保存 CSV")
    monitor.add_argument("--interval", type=float, default=config.interval)
    monitor.add_argument("--count", type=int, default=0, help="0=持续运行")
    monitor.add_argument("--save", action="store_true", help="自动保存 CSV 到 log/data")
    monitor.add_argument("--csv", help="自定义 CSV 路径；默认保存到 log/data")
    backup = sub.add_parser("backup", help="备份当前配置到 log/backups")
    backup.add_argument("file", nargs="?")
    mode = sub.add_parser("mode", help="设置 EASY/HYS/WCMP；写前自动备份")
    mode.add_argument("kind", choices=["easy", "hys", "window"])
    mode.add_argument("--threshold")
    mode.add_argument("--low")
    mode.add_argument("--high")
    mode.add_argument("--polarity", choices=["no", "nc"])
    profile = sub.add_parser("profile", help="应用 config/project.json 中的测试配置")
    profile.add_argument("name", choices=sorted(config.profiles))
    restore = sub.add_parser("restore", help="恢复备份中的模式测试参数")
    restore.add_argument("file")
    sub.add_parser("actuators", help="显示真空泵和排气阀控制的配置状态")
    control = sub.add_parser("control", help="持续读压并预览吸附、补抽、释放状态机")
    control.add_argument("--interval", type=float, default=config.interval)
    control.add_argument("--start", action="store_true", help="启动后立即进入吸附状态")
    control.add_argument("--count", type=int, default=0, help="读取次数；0=持续运行")
    relay = sub.add_parser("relay-probe", help="只读检查 RS485 继电器，不切换输出")
    relay_config = config.raw.get("relay", {})
    manual_test = config.raw.get("manual_test", {})
    relay.add_argument("--relay-port", default=relay_config.get("port", "/dev/ttyS3"))
    relay.add_argument("--relay-baud", type=int, default=relay_config.get("baud", 9600))
    relay.add_argument("--relay-slave", type=lambda value: int(value, 0), default=relay_config.get("slave", 67),
                       help="继电器站号，支持十进制 67 或十六进制 0x43")
    for command, label in (("pump-test", "Y1 气泵"), ("valve-test", "Y2 排气阀")):
        alias = next(short for short, long_name in TEST_ALIASES.items() if long_name == command)
        trial = sub.add_parser(command, aliases=[alias],
                               help="%s通电并持续显示压力；关闭后继续观察到零压" % label)
        default_seconds = manual_test.get("pump_seconds" if command == "pump-test" else "valve_seconds", 2.0)
        trial.set_defaults(default_test_seconds=default_seconds)
        trial.add_argument("seconds_positional", nargs="?", type=float, help="通电秒数，如 p 20、v 2")
        trial.add_argument("--seconds", type=float, default=default_seconds,
                           help="运行秒数；默认取 manual_test 配置，0=持续运行，Ctrl+C 关闭")
        trial.add_argument("--release-max-seconds", type=float,
                           default=manual_test.get("natural_release_max_seconds", 0.0),
                           help="关闭输出后最长观察秒数；0=持续到零压确认或 Ctrl+C")
        trial.add_argument("--interval", type=float, default=config.interval,
                           help="压力采样间隔；默认取 monitor.interval_seconds")
        trial.add_argument("--relay-port", default=relay_config.get("port", "/dev/ttyS3"))
        trial.add_argument("--relay-baud", type=int, default=relay_config.get("baud", 9600))
        trial.add_argument("--relay-slave", type=lambda value: int(value, 0), default=relay_config.get("slave", 67))
        if command == "valve-test":
            trial.add_argument("--until-zero", action="store_true", help="压力回到零压范围并保持确认后关闭 Y2")
    for command, description in (
            ("cycle-test", "Y1 抽气后打开 Y2 排气并监测到零压"),
            ("natural-cycle-test", "Y1 抽气后 Y2 保持关闭，自然放气并监测到零压"),
            ("overlap-test", "先 Y2 ON 再 Y1 ON 同时通电，结束时两路关闭并监测回零")):
        alias = next(short for short, long_name in TEST_ALIASES.items() if long_name == command)
        cycle = sub.add_parser(command, aliases=[alias], help=description)
        cycle.set_defaults(default_test_seconds=manual_test.get("pump_seconds", 2.0))
        cycle.add_argument("seconds_positional", nargs="?", type=float, help="Y1 抽气秒数，如 c 20、n 20、o 5")
        cycle.add_argument("--pump-seconds", "--seconds", type=float,
                           default=manual_test.get("pump_seconds", 2.0), help="Y1 抽气秒数，须大于 0")
        if command == "cycle-test":
            cycle.add_argument("--vent-max-seconds", type=float,
                               default=manual_test.get("cycle_vent_max_seconds", 0.0),
                               help="Y2 最长放气秒数；0=持续到零压确认或 Ctrl+C")
        else:
            cycle.add_argument("--release-max-seconds", type=float, dest="vent_max_seconds",
                               default=manual_test.get("natural_release_max_seconds", 0.0),
                               help="自然放气最长观察秒数；0=持续到零压确认或 Ctrl+C")
        cycle.add_argument("--interval", type=float, default=config.interval,
                           help="压力采样间隔；默认取 monitor.interval_seconds")
        cycle.add_argument("--relay-port", default=relay_config.get("port", "/dev/ttyS3"))
        cycle.add_argument("--relay-baud", type=int, default=relay_config.get("baud", 9600))
        cycle.add_argument("--relay-slave", type=lambda value: int(value, 0), default=relay_config.get("slave", 67))
    loop_config = config.raw.get("pump_loop", {})
    loop = sub.add_parser("pump-loop", aliases=["l", "1"],
                          help="Y1 单独抽气到稳定、关泵自然回零，重复指定次数并自动记录一份完整日志")
    loop.add_argument("cycles", nargs="?", type=int, default=loop_config.get("cycles", 10),
                      help="循环次数；默认 10，如 1 10")
    loop.add_argument("--min-pump-seconds", type=float, default=loop_config.get("min_pump_seconds", 5.0),
                      help="每次抽气至少持续时间；默认 5 秒")
    loop.add_argument("--pump-max-seconds", type=float, default=loop_config.get("pump_max_seconds", 30.0),
                      help="每次抽气最长时间；稳定未确认即停止整轮")
    loop.add_argument("--release-max-seconds", type=float, default=loop_config.get("release_max_seconds", 30.0),
                      help="每次自然回零最长时间；未回零即停止整轮")
    loop.add_argument("--interval", type=float, default=config.interval)
    loop.add_argument("--relay-port", default=relay_config.get("port", "/dev/ttyS3"))
    loop.add_argument("--relay-baud", type=int, default=relay_config.get("baud", 9600))
    loop.add_argument("--relay-slave", type=lambda value: int(value, 0), default=relay_config.get("slave", 67))
    cup_cycle = sub.add_parser("cup-cycle", aliases=["cc"],
                               help="指定吸盘按当前泵阀均 COM+NO 的接线抽气、保压、放气并观察回零")
    cup_cycle.add_argument("cup", type=int, choices=(1, 2, 3, 4), help="吸盘编号")
    cup_cycle.add_argument("pump_seconds_positional", nargs="?", type=float,
                           help="抽气秒数，例如 cc 1 5")
    cup_cycle.add_argument("--pump-seconds", type=float, default=5.0)
    cup_cycle.add_argument("--hold-seconds", type=float, default=0.0)
    cup_cycle.add_argument("--release-max-seconds", type=float, default=30.0)
    cup_cycle.add_argument("--interval", type=float, default=config.interval)
    all_cycle = sub.add_parser("all-cycle", aliases=["all"],
                               help="四吸盘同时抽气，全部停泵后四阀放气，逐杯确认回零")
    all_cycle.add_argument("pump_seconds_positional", nargs="?", type=float,
                           help="四泵抽气秒数，例如 all 20")
    all_cycle.add_argument("--pump-seconds", type=float, default=20.0)
    all_cycle.add_argument("--hold-seconds", type=float, default=0.0)
    all_cycle.add_argument("--release-max-seconds", type=float, default=30.0)
    all_cycle.add_argument("--interval", type=float, default=config.interval)
    for name, label in (("pump", "气泵"), ("valve", "电磁阀")):
        isolated = sub.add_parser(name, help="只运行指定吸盘的%s，并显示压力与回零时间" % label)
        isolated.add_argument("cup", type=int, choices=(1, 2, 3, 4), help="吸盘编号")
        isolated.add_argument("seconds", type=float, help="%s至少通电秒数" % label)
        isolated.add_argument("--zero-max-seconds", type=float, default=30.0,
                              help="工作结束后最长观察回零秒数，默认 30")
        isolated.add_argument("--interval", type=float, default=config.interval)
    gait = sub.add_parser("gait", help="按传感器 ID 换步；当前阀保持 ON 至下一条命令")
    gait.add_argument("step", choices=("4", "8", "12", "16", "finish", "status", "stop"))
    gait_config = config.raw.get("gait", {})
    gait.add_argument("--support-kpa", type=float,
                      default=gait_config.get("support_kpa", -20.0))
    gait.add_argument("--support-max-seconds", type=float,
                      default=gait_config.get("support_max_seconds", 30.0))
    gait.add_argument("--measure-max-seconds", type=float,
                      default=gait_config.get("measure_max_seconds", 30.0),
                      help="换步后观察稳压和回零的最长秒数；超时保留当前泵阀状态")
    gait.add_argument("--interval", type=float, default=config.interval)
    return parser


def resolve_path(root, value, default_dir=None):
    if value is None:
        return None
    path = Path(value)
    if path.is_absolute():
        return path
    direct = root / path
    if direct.exists() or default_dir is None:
        return direct
    return default_dir / path


def doctor(config, paths):
    print("项目目录: " + str(config.root))
    print("配置文件: " + str(config.root / "config" / "project.json"))
    print("传感器: %s / %s" % (config.sensor.model, config.sensor.output_type))
    print("串口: %s，baud=%d，slave=%d" % (config.sensor.port, config.sensor.baud, config.sensor.slave))
    print("串口节点: " + ("存在" if Path(config.sensor.port).exists() else "不存在"))
    print("Python: " + sys.version.split()[0])
    print("日志目录: " + str(paths.log))
    enabled = bool(config.raw.get("actuators", {}).get("enabled"))
    print("泵阀自动控制: " + ("已启用" if enabled else "未启用（手动试运行命令可用）"))
    if not enabled:
        print("原因: " + str(config.raw.get("actuators", {}).get("reason", "未配置")))
    relay = config.raw.get("relay", {})
    print("继电器配置: %s，%s 路，baud=%s，slave=%s" % (
        relay.get("port", "未配置"), relay.get("channels", "未配置"),
        relay.get("baud", "未配置"), relay.get("slave", "未配置")))
    if config.raw.get("hardware_profile") == "four_cup_eight_relay_manual_cycle":
        for number in range(1, 5):
            selected_cup(config, number)
        print("四吸盘程序接线校验: 泵 CH1～4 COM+NO；阀 CH5～8 COM+NO")
        print("cc/all 动作顺序: 抽气泵 ON/阀 OFF → 停泵 → 放气阀 ON → 回零后泵阀 OFF")
        print("四吸盘同时测试命令: sh run.sh all 20")
        print("单路测试命令: sh run.sh pump 1 20 / sh run.sh valve 1 3")
        print("逐腿测试命令: sh run.sh gait 4 → gait 8 → gait 12 → gait 16 → gait finish")
        print("逐腿交接模式: 当前阀持续 ON，下一条 gait 命令才关闭；不等待新泵达到门槛")


def run_command(args, config, paths):
    if args.command == "doctor":
        doctor(config, paths)
        return 0
    if args.command == "control" and config.raw.get("hardware_profile") == "four_cup_eight_relay_manual_cycle":
        raise SensorError("旧单吸盘 control 预览不适用于四吸盘接线；待四路传感器轮询和新继电器协议接入后再启用")
    if args.command == "actuators":
        actuator = config.raw.get("actuators", {})
        print("enabled=" + str(bool(actuator.get("enabled"))).lower())
        print(str(actuator.get("reason", "未配置")))
        return 0
    if args.command in ("cup-cycle", "all-cycle", "pump", "valve", "gait"):
        if (config.raw.get("hardware_profile") != "four_cup_eight_relay_manual_cycle" or
                config.raw.get("relay", {}).get("model") != "Waveshare Modbus RTU Relay (B)"):
            raise SensorError("当前设备配置不是已核对的微雪 B 款四吸盘接线")
        cups = ([selected_cup(config, args.cup)] if args.command in ("cup-cycle", "pump", "valve") else
                [selected_cup(config, number) for number in range(1, 5)])
        relay_config = RelayConfig.from_dict(config.raw.get("relay", {}))
        sensor_config = replace(config.sensor, slave=cups[0]["sensor_slave"])
        if sensor_config.port == relay_config.port:
            raise SensorError("传感器与继电器须使用不同串口")
        with LinuxRS485Transport(sensor_config, verbose=args.verbose, rs485_rts=args.rs485_rts) as sensor_transport, \
                LinuxRS485Transport(relay_config, verbose=args.verbose, rs485_rts=args.rs485_rts) as relay_transport:
            relay = WaveshareEightRelay(relay_transport, relay_config)
            timing = TimingSettings.from_dict(config.raw.get("timing", {}))
            if args.command == "cup-cycle":
                run_cup_cycle(relay, JC101Sensor(sensor_transport, sensor_config.slave),
                              cups[0], args.pump_seconds, args.hold_seconds,
                              args.release_max_seconds, args.interval,
                              timing_settings=timing,
                              records_path=paths.records / "cup_cycles.jsonl")
            elif args.command == "all-cycle":
                sensors = {cup["cup"]: JC101Sensor(sensor_transport, cup["sensor_slave"])
                           for cup in cups}
                run_all_cups(relay, sensors, cups, args.pump_seconds,
                             args.hold_seconds, args.release_max_seconds,
                             args.interval, timing_settings=timing,
                             records_path=paths.records / "cup_cycles.jsonl")
            elif args.command in ("pump", "valve"):
                run_isolated_actuator(
                    relay, JC101Sensor(sensor_transport, sensor_config.slave),
                    cups[0], args.command, args.seconds, args.zero_max_seconds,
                    args.interval, timing_settings=timing,
                    records_path=paths.records / "isolated_tests.jsonl")
            else:
                sensors = {cup["sensor_slave"]: JC101Sensor(
                    sensor_transport, cup["sensor_slave"]) for cup in cups}
                mapping = {cup["sensor_slave"]: cup for cup in cups}
                step = int(args.step) if args.step.isdigit() else args.step
                run_gait_step(relay, sensors, mapping, step,
                              support_kpa=args.support_kpa,
                              support_max_seconds=args.support_max_seconds,
                              measure_max_seconds=args.measure_max_seconds,
                              timing_settings=timing,
                              interval=args.interval,
                              records_path=paths.records / "gait_steps.jsonl")
        return 0
    if args.command in ("relay-probe", "pump-test", "valve-test", "cycle-test", "natural-cycle-test", "overlap-test", "pump-loop"):
        if config.raw.get("hardware_profile") == "four_cup_eight_relay_manual_cycle":
            if args.command != "relay-probe":
                raise SensorError("当前为四吸盘/八路继电器新接线；旧泵阀动作命令已停用，8 路模块仅开放只读 relay-probe")
            if args.relay_baud is None or args.relay_slave is None:
                raise SensorError("新八路继电器站号/波特率未实测；只读探测须明确指定 --relay-slave 和 --relay-baud")
            relay_config = RelayConfig.from_dict(
                config.raw.get("relay", {}), port=args.relay_port,
                baud=args.relay_baud, slave=args.relay_slave)
            with LinuxRS485Transport(relay_config, verbose=args.verbose, rs485_rts=args.rs485_rts) as transport:
                relay = WaveshareEightRelayProbe(transport, relay_config)
                coils = relay.read_coils()
                print("八路继电器线圈状态（只读；不等于触点实际测量）")
                for channel, active in enumerate(coils, 1):
                    print("CH%d: %s" % (channel, "ON" if active else "OFF"))
                try:
                    identity = relay.read_identity()
                    print("V3 地址寄存器 0x4000: %d" % identity["address"])
                    print("V3 串口寄存器 0x2000: 0x%04X，波特率候选 %s" %
                          (identity["serial"], identity["baud"]))
                    print("V3 软件版本寄存器 0x8000: 0x%04X" % identity["version"])
                    if identity["address"] != relay_config.slave or identity["baud"] != relay_config.baud:
                        print("注意：寄存器值与本次通讯参数不一致，需核对具体模块版本。")
                except (SensorError, OSError) as exc:
                    print("V3 身份寄存器未全部读出：%s；八路线圈读取结果仍可作为只读联调依据。" % exc)
            return 0
        relay_config = RelayConfig.from_dict(
            config.raw.get("relay", {}),
            port=args.relay_port, baud=args.relay_baud, slave=args.relay_slave,
        )
        if args.command == "relay-probe":
            with LinuxRS485Transport(relay_config, verbose=args.verbose, rs485_rts=args.rs485_rts) as transport:
                relay = FourChannelRelay(transport, relay_config)
                coils = relay.read_coils()
                print("四路继电器线圈状态（只读；不等于触点实际测量）")
                for channel, active in enumerate(coils, 1):
                    print("Y%d: %s" % (channel, "ON" if active else "OFF"))
                inputs = relay.read_inputs()
                print("四路输入状态（只读）")
                for channel, active in enumerate(inputs, 1):
                    print("X%d: %s" % (channel, "TRIGGERED" if active else "IDLE"))
                identity = relay.read_identity()
                print("地址寄存器 0x0032: %s" % identity["address_register"])
                print("波特率寄存器 0x0033: %s -> %s" % (
                    identity["baud_code"], identity["baud_register"]))
                print("Y1～Y4 工作模式: " + ", ".join(str(item) for item in identity["modes"]))
                if any(mode != 0 for mode in identity["modes"][:2]):
                    print("注意：Y1/Y2 不是普通模式，后续控制逻辑不能直接使用。")
        else:
            sensor_config = replace(config.sensor, port=args.port, baud=args.baud,
                                    slave=args.slave, timeout=args.timeout)
            if sensor_config.port == relay_config.port:
                raise SensorError("传感器与继电器须使用不同串口")
            with LinuxRS485Transport(sensor_config, verbose=args.verbose, rs485_rts=args.rs485_rts) as sensor_transport, \
                    LinuxRS485Transport(relay_config, verbose=args.verbose, rs485_rts=args.rs485_rts) as relay_transport:
                sensor = JC101Sensor(sensor_transport, sensor_config.slave)
                relay = FourChannelRelay(relay_transport, relay_config)
                record_path = paths.records / "actuator_events.jsonl"
                timing_settings = TimingSettings.from_dict(config.raw.get("timing", {}))
                if args.command == "pump-loop":
                    run_pump_loop(relay, sensor, args.cycles, args.min_pump_seconds,
                                  args.pump_max_seconds, args.release_max_seconds, args.interval,
                                  timing_settings=timing_settings)
                elif args.command in ("cycle-test", "natural-cycle-test"):
                    run_cycle_test(relay, sensor, args.pump_seconds, args.vent_max_seconds,
                                   args.interval, records_path=record_path,
                                   timing_settings=timing_settings, cycle_id=paths.stamp(),
                                   release_mode="natural" if args.command == "natural-cycle-test" else "valve")
                elif args.command == "overlap-test":
                    run_overlap_test(relay, sensor, args.pump_seconds, args.vent_max_seconds,
                                     args.interval, records_path=record_path,
                                     timing_settings=timing_settings, cycle_id=paths.stamp())
                else:
                    run_single_test(relay, sensor, 1 if args.command == "pump-test" else 2,
                                    args.seconds, args.release_max_seconds, args.interval,
                                    records_path=record_path, timing_settings=timing_settings,
                                    cycle_id=paths.stamp(),
                                    stop_at_zero=getattr(args, "until_zero", False))
        return 0
    sensor_config = replace(
        config.sensor,
        port=args.port,
        baud=args.baud,
        slave=args.slave,
        timeout=args.timeout,
    )
    config = replace(config, sensor=sensor_config)
    with LinuxRS485Transport(sensor_config, verbose=args.verbose, rs485_rts=args.rs485_rts) as transport:
        controller = SuctionController(JC101Sensor(transport, sensor_config.slave), config, paths)
        if args.command == "probe":
            controller.probe()
        elif args.command == "status":
            controller.status()
        elif args.command == "monitor":
            if args.interval < 0.05 or args.count < 0:
                raise SensorError("interval 至少 0.05 秒，count 不能为负数")
            if args.csv:
                csv_path = resolve_path(config.root, args.csv)
            elif args.save:
                csv_path = paths.unique(paths.data, "pressure", ".csv")
            else:
                csv_path = None
            controller.monitor(args.interval, args.count, csv_path)
        elif args.command == "backup":
            target = resolve_path(config.root, args.file, paths.backups) if args.file else None
            controller.backup(target)
        elif args.command == "mode":
            controller.set_mode(args.kind, args.threshold, args.low, args.high, args.polarity)
        elif args.command == "profile":
            controller.apply_profile(args.name)
        elif args.command == "restore":
            target = resolve_path(config.root, args.file, paths.backups)
            controller.restore(target)
        elif args.command == "control":
            if config.raw.get("actuators", {}).get("enabled"):
                raise SensorError("当前没有继电器驱动实现，禁止将 actuators.enabled 设为 true")
            settings = ControlSettings.from_dict(config.raw.get("control", {}))
            runtime = PressureControlRuntime(controller.sensor, settings, paths, args.interval)
            runtime.run(start=args.start, count=args.count)
    return 0


def main(argv=None, project_root=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    bootstrap = argparse.ArgumentParser(add_help=False)
    bootstrap.add_argument("--project-root", default=project_root or os.getcwd())
    known, _ = bootstrap.parse_known_args(argv)
    try:
        config = load_config(known.project_root)
        parser = build_parser(config)
        args = parser.parse_args(argv)
        args.command = "pump-loop" if args.command in ("l", "1") else TEST_ALIASES.get(args.command, args.command)
        if args.command == "cc":
            args.command = "cup-cycle"
        if args.command == "all":
            args.command = "all-cycle"
        if args.command in ("cup-cycle", "all-cycle") and args.pump_seconds_positional is not None:
            if args.pump_seconds != (5.0 if args.command == "cup-cycle" else 20.0):
                parser.error("位置抽气秒数与 --pump-seconds 请二选一")
            args.pump_seconds = args.pump_seconds_positional
        if args.command in TEST_ALIASES.values() and args.seconds_positional is not None:
            option = "pump_seconds" if args.command in ("cycle-test", "natural-cycle-test", "overlap-test") else "seconds"
            if getattr(args, option) != args.default_test_seconds:
                parser.error("位置秒数与 --seconds/--pump-seconds 请二选一")
            setattr(args, option, args.seconds_positional)
        if not 1 <= args.slave <= 247 or not 0 < args.timeout <= 30:
            parser.error("从站地址须 1～247，timeout 须大于 0 且不超过 30 秒")
        paths = ProjectPaths(config.root)
        paths.ensure()
        def execute():
            try:
                return run_command(args, config, paths)
            except KeyboardInterrupt:
                if args.command == "gait":
                    print("\n逐腿测试已中断；泵阀可能保持 ON。先运行 gait status 核对全部通道。", file=sys.stderr)
                elif args.command in ("cup-cycle", "all-cycle", "pump", "valve"):
                    print("\n吸盘测试已中断；程序已尝试让泵阀继电器都 OFF（当前 COM+NO 接线会使两者断电）。压力未必已回零，请核对实际状态。", file=sys.stderr)
                elif args.command in ("pump-test", "valve-test", "cycle-test", "natural-cycle-test", "overlap-test", "pump-loop"):
                    print("\n试运行已中断；请确认相应通道已读回 OFF，必要时切断负载电源。", file=sys.stderr)
                else:
                    print("\n已停止。串口关闭；传感器中已写入的参数不会自动撤销。", file=sys.stderr)
                return 130
            except (SensorError, OSError, ValueError, KeyError) as exc:
                print("ERROR: " + str(exc), file=sys.stderr)
                return 1
        should_log = (args.log or args.command in ("pump-loop", "all-cycle", "gait") or
                      args.command in config.runtime_commands)
        if not should_log:
            return execute()
        log_path = paths.unique(paths.runtime, args.command, ".log")
        with RuntimeLog(log_path):
            print("开始时间: " + dt.datetime.now().astimezone().isoformat(timespec="seconds"))
            print("命令: " + shlex.join(["sh", "run.sh"] + argv))
            result = execute()
            print("退出码: %d" % result)
            return result
    except SensorError as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
