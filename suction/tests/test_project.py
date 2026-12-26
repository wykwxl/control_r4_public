# 功能与用途：自动化回归：检查吸盘的吸盘协议、配置、日志和应用控制层，用于板端或隔离测试环境中的功能验证。
"""Hardware-free tests for protocol, controller, storage, and logging behavior."""
import contextlib
import csv
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from suction_app.config import ProjectConfig, SensorConfig, load_config
from suction_app.cli import build_parser, main
from suction_app.controller import SuctionController
from suction_app.paths import ProjectPaths
from suction_app.protocol import SensorError, crc16, decode_reply, frame, signed_u16
from suction_app.sensor import JC101Sensor, kpa_to_raw


class SimulatedPeer:
    def __init__(self):
        self.registers = {
            0x10: -15 & 0xFFFF, 0x11: -5 & 0xFFFF, 0x12: -15 & 0xFFFF,
            0x13: 1, 0x14: 0, 0x15: 1, 0x16: 1, 0x17: 0, 0x18: 3,
            0x19: 0, 0x1A: 0,
        }
        self.pressure = -3 & 0xFFFF
        self.writes = []
        self.corrupt_echo = False

    def exchange(self, packet, function):
        if len(packet) != 8 or crc16(packet) != 0:
            raise AssertionError("invalid request")
        slave, code, register, value = struct.unpack(">BBHH", packet[:-2])
        if slave != 18 or code != function:
            raise AssertionError("wrong station/function")
        if code == 4:
            return frame(bytes([slave, code, 2]) + struct.pack(">H", self.pressure))
        if code == 3:
            values = [self.registers[item] for item in range(register, register + value)]
            return frame(bytes([slave, code, value * 2]) + struct.pack(">" + "H" * value, *values))
        if code == 6:
            updated = dict(self.registers)
            updated[register] = value
            if signed_u16(updated[0x12]) > signed_u16(updated[0x11]):
                return frame(bytes([slave, 0x86, 4]))
            self.registers = updated
            self.writes.append((register, value))
            if self.corrupt_echo:
                return frame(struct.pack(">BBHH", slave, 6, register, value ^ 1))
            return packet
        raise AssertionError("unexpected function")


class ProjectTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        root = Path(self.temp.name)
        self.paths = ProjectPaths(root)
        self.paths.ensure()
        sensor_config = SensorConfig("JC-101-RS485-P", "PNP", "/dev/ttyS0", 19200, 18, 1.0)
        raw = {
            "sensor": {},
            "actuators": {"enabled": False},
            "mode_profiles": {
                "weak-hys": {"kind": "hys", "low_kpa": -0.3, "high_kpa": -0.1, "polarity": "nc"}
            },
        }
        self.config = ProjectConfig(root, raw, sensor_config, 0.5, raw["mode_profiles"], ("mode", "profile", "restore"))
        self.peer = SimulatedPeer()
        self.sensor = JC101Sensor(self.peer, 18)
        self.controller = SuctionController(self.sensor, self.config, self.paths)
        self.stdout = contextlib.redirect_stdout(io.StringIO())
        self.stdout.__enter__()
        self.no_sleep = patch("suction_app.sensor.time.sleep")
        self.no_sleep.start()

    def tearDown(self):
        self.no_sleep.stop()
        self.stdout.__exit__(None, None, None)
        self.temp.cleanup()

    def test_known_crc_and_signed_pressure(self):
        self.assertEqual(frame(bytes.fromhex("12 04 00 01 00 01")), bytes.fromhex("12 04 00 01 00 01 62 A9"))
        self.assertEqual(crc16(b"123456789"), 0x4B37)
        self.assertEqual(signed_u16(self.sensor.read_pressure_raw()), -3)

    def test_invalid_replies_are_rejected(self):
        valid = frame(bytes.fromhex("12 04 02 FF FD"))
        self.assertEqual(decode_reply(valid, 18, 4, count=1), [0xFFFD])
        invalid = [
            valid[:-1] + bytes([valid[-1] ^ 1]),
            frame(bytes.fromhex("13 04 02 00 00")),
            frame(bytes.fromhex("12 03 02 00 00")),
            frame(bytes.fromhex("12 84 02")),
        ]
        for packet in invalid:
            with self.subTest(packet=packet.hex()), self.assertRaises(SensorError):
                decode_reply(packet, 18, 4, count=1)

    def test_kpa_validation(self):
        self.assertEqual(kpa_to_raw("-0.3"), -3)
        for value in ("-100.1", "100.1", "0.01", "NaN", "Infinity"):
            with self.subTest(value=value), self.assertRaises(SensorError):
                kpa_to_raw(value)

    def test_write_echo_and_readback(self):
        self.sensor.write_verified(0x10, -3)
        self.assertEqual(self.peer.registers[0x10], 0xFFFD)
        self.peer.corrupt_echo = True
        with self.assertRaises(SensorError):
            self.sensor.write_verified(0x10, -2)

    def test_profile_writes_and_creates_backup(self):
        backup = self.controller.apply_profile("weak-hys")
        self.assertTrue(backup.exists())
        self.assertEqual(signed_u16(self.peer.registers[0x12]), -3)
        self.assertEqual(signed_u16(self.peer.registers[0x11]), -1)
        self.assertEqual(self.peer.registers[0x13], 1)
        self.assertEqual(self.peer.registers[0x16], 1)

    def test_restore_accepts_legacy_backup_and_restores(self):
        legacy = self.paths.backups / "legacy_original.json"
        registers = {"%04X" % key: value for key, value in self.peer.registers.items() if key <= 0x19}
        legacy.write_text(json.dumps({
            "schema": 1, "model": "JC-101-RS485", "slave": 18, "baud": 19200,
            "registers": registers,
        }), encoding="utf-8")
        self.controller.set_mode("hys", low="-0.3", high="-0.1", polarity="nc")
        self.controller.restore(legacy)
        self.assertEqual(signed_u16(self.peer.registers[0x12]), -15)
        self.assertEqual(signed_u16(self.peer.registers[0x11]), -5)

    def test_wrong_unit_prevents_all_mode_writes(self):
        self.peer.registers[0x15] = 4
        with self.assertRaises(SensorError):
            self.controller.set_mode("hys", low="-0.3", high="-0.1", polarity="nc")
        self.assertEqual(self.peer.writes, [])

    def test_monitor_logs_error_without_stale_pressure(self):
        csv_path = self.paths.data / "test.csv"
        original = self.sensor.read_pressure_raw
        calls = 0
        def read_pressure():
            nonlocal calls
            calls += 1
            if calls == 2:
                raise SensorError("simulated timeout")
            return original()
        with patch.object(self.sensor, "read_pressure_raw", side_effect=read_pressure), patch("suction_app.controller.time.sleep"):
            self.controller.monitor(0.05, 2, csv_path)
        with csv_path.open(encoding="utf-8-sig", newline="") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual(rows[0]["pressure_kpa"], "-0.3")
        self.assertEqual(rows[1]["pressure_kpa"], "")
        self.assertEqual(rows[1]["pressure_raw_signed"], "")
        self.assertIn("timeout", rows[1]["error"])

    def test_existing_log_is_not_overwritten(self):
        path = self.paths.data / "exists.csv"
        path.write_text("keep", encoding="utf-8")
        with self.assertRaises(FileExistsError):
            self.controller.monitor(0.05, 1, path)
        self.assertEqual(path.read_text(encoding="utf-8"), "keep")

    def test_live_monitor_without_csv_creates_no_data_file(self):
        with patch("suction_app.controller.time.sleep"):
            result = self.controller.monitor(0.05, 1, None)
        self.assertIsNone(result)
        self.assertEqual(list(self.paths.data.glob("*.csv")), [])


class ProjectConfigurationTests(unittest.TestCase):
    def test_shared_default_interval_and_manual_test_defaults(self):
        config = load_config(Path(__file__).resolve().parents[1])
        parser = build_parser(config)
        for command in ("monitor", "control", "pump-test", "valve-test", "cycle-test", "natural-cycle-test", "overlap-test"):
            self.assertEqual(parser.parse_args([command]).interval, 0.3)
        self.assertEqual(parser.parse_args(["pump-test"]).seconds, 2.0)
        self.assertEqual(parser.parse_args(["valve-test", "--seconds", "5"]).seconds, 5.0)
        self.assertEqual(parser.parse_args(["cycle-test", "--pump-seconds", "20"]).pump_seconds, 20.0)
        self.assertEqual(parser.parse_args(["cycle-test"]).vent_max_seconds, 0.0)
        self.assertEqual(parser.parse_args(["natural-cycle-test"]).vent_max_seconds, 0.0)
        self.assertEqual(parser.parse_args(["overlap-test", "--pump-seconds", "20"]).pump_seconds, 20.0)
        for alias in ("p", "v", "c", "n", "o"):
            self.assertEqual(parser.parse_args([alias, "20"]).seconds_positional, 20.0)

    def test_short_commands_dispatch_with_positional_seconds(self):
        root = Path(__file__).resolve().parents[1]
        for alias, command in (("p", "pump-test"), ("v", "valve-test"),
                               ("c", "cycle-test"), ("n", "natural-cycle-test"),
                               ("o", "overlap-test")):
            with self.subTest(alias=alias), \
                    patch("suction_app.cli.ProjectPaths.ensure"), \
                    patch("suction_app.cli.run_command", return_value=0) as dispatch:
                self.assertEqual(main(["--project-root", str(root), alias, "20"]), 0)
                args = dispatch.call_args.args[0]
                self.assertEqual(args.command, command)
                self.assertEqual(getattr(args, "seconds" if alias in "pv" else "pump_seconds"), 20)

    def test_pump_loop_short_command_creates_one_full_log(self):
        source = Path(__file__).resolve().parents[1] / "config" / "project.json"
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "config").mkdir()
            (root / "config" / "project.json").write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
            with patch("suction_app.cli.run_command", return_value=0) as dispatch:
                self.assertEqual(main(["--project-root", str(root), "1", "2"]), 0)
            args = dispatch.call_args.args[0]
            self.assertEqual((args.command, args.cycles), ("pump-loop", 2))
            logs = list((root / "log" / "runtime").glob("pump-loop_*.log"))
            self.assertEqual(len(logs), 1)
            self.assertIn("sh run.sh", logs[0].read_text(encoding="utf-8"))

    def test_new_eight_channel_profile_blocks_legacy_relay_commands_before_open(self):
        source = Path(__file__).resolve().parents[1] / "config" / "project.json"
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "config").mkdir()
            (root / "config" / "project.json").write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
            for command in (("p", "2"), ("v", "2"), ("1",), ("control",)):
                with self.subTest(command=command), \
                        patch("suction_app.cli.LinuxRS485Transport") as transport, \
                        contextlib.redirect_stderr(io.StringIO()) as errors:
                    self.assertEqual(main(["--project-root", str(root), *command]), 1)
                    self.assertIn("ERROR:", errors.getvalue())
                    transport.assert_not_called()

    def test_cup_cycle_routes_second_cup_to_sensor_8_and_channels_2_6(self):
        source = Path(__file__).resolve().parents[1] / "config" / "project.json"
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "config").mkdir()
            (root / "config" / "project.json").write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
            with patch("suction_app.cli.LinuxRS485Transport") as transport, \
                    patch("suction_app.cli.run_cup_cycle") as cycle:
                self.assertEqual(main(["--project-root", str(root), "cc", "2", "3"]), 0)
            self.assertEqual(transport.call_args_list[0].args[0].slave, 8)
            self.assertEqual(transport.call_args_list[1].args[0].slave, 1)
            self.assertEqual(cycle.call_args.args[1].slave, 8)
            self.assertEqual(cycle.call_args.args[2]["pump_channel"], 2)
            self.assertEqual(cycle.call_args.args[2]["vent_channel"], 6)
            self.assertEqual(cycle.call_args.args[3], 3.0)

    def test_all_cycle_routes_four_ids_on_one_sensor_port_and_logs(self):
        source = Path(__file__).resolve().parents[1] / "config" / "project.json"
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "config").mkdir()
            (root / "config" / "project.json").write_text(
                source.read_text(encoding="utf-8"), encoding="utf-8")
            with patch("suction_app.cli.LinuxRS485Transport") as transport, \
                    patch("suction_app.cli.run_all_cups") as cycle:
                self.assertEqual(main(["--project-root", str(root), "all", "20"]), 0)
            self.assertEqual(transport.call_count, 2)
            sensors = cycle.call_args.args[1]
            self.assertEqual([sensors[number].slave for number in range(1, 5)],
                             [4, 8, 12, 16])
            self.assertEqual(cycle.call_args.args[3], 20.0)
            self.assertEqual(len(list((root / "log" / "runtime").glob("all-cycle_*.log"))), 1)

    def test_isolated_commands_route_cup_to_correct_channel(self):
        root = Path(__file__).resolve().parents[1]
        for command, cup_number, expected_channel in (("pump", 3, 3),
                                                       ("valve", 2, 6)):
            with self.subTest(command=command), \
                    patch("suction_app.cli.LinuxRS485Transport"), \
                    patch("suction_app.cli.run_isolated_actuator") as isolated:
                self.assertEqual(main(["--project-root", str(root), command,
                                       str(cup_number), "2"]), 0)
                args = isolated.call_args.args
                self.assertEqual(args[1].slave, cup_number * 4)
                self.assertEqual(args[2]["pump_channel" if command == "pump"
                                         else "vent_channel"], expected_channel)
                self.assertEqual((args[3], args[4]), (command, 2.0))

    def test_gait_routes_four_sensors_on_one_port(self):
        source = Path(__file__).resolve().parents[1] / "config" / "project.json"
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "config").mkdir()
            (root / "config" / "project.json").write_text(
                source.read_text(encoding="utf-8"), encoding="utf-8")
            with patch("suction_app.cli.LinuxRS485Transport") as transport, \
                    patch("suction_app.cli.run_gait_step") as gait:
                self.assertEqual(main(["--project-root", str(root), "gait", "8"]), 0)
            self.assertEqual(transport.call_count, 2)
            self.assertEqual(set(gait.call_args.args[1]), {4, 8, 12, 16})
            self.assertEqual(gait.call_args.args[3], 8)


if __name__ == "__main__":
    unittest.main()
