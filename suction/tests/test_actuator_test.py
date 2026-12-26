# 功能与用途：自动化回归：检查吸盘的模拟Modbus设备下的泵阀反馈和退出清理，用于板端或隔离测试环境中的功能验证。
"""Live feedback and safe stop tests with simulated Modbus peers."""
import contextlib
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest

from suction_app.actuator_test import (run_actuator_test, run_cycle_test,
                                       run_overlap_test, run_pump_loop, run_single_test)
from suction_app.protocol import SensorError
from suction_app.relay import FourChannelRelay, RelayConfig
from test_relay import RelayPeer


class FakeSensor:
    def __init__(self, values=(0, -10, -20, -30), fail_after=None):
        self.values = values
        self.read_count = 0
        self.fail_after = fail_after

    def read(self, address):
        assert address == 0x0015
        return [1]

    def read_pressure_raw(self):
        if self.fail_after is not None and self.read_count >= self.fail_after:
            raise SensorError("模拟传感器断线")
        value = self.values[min(self.read_count, len(self.values) - 1)]
        self.read_count += 1
        return value & 0xFFFF

    def read_out1(self):
        return 0


class FakeClock:
    def __init__(self):
        self.value = 0.0

    def now(self):
        return self.value

    def sleep(self, seconds):
        self.value += seconds


class ActuatorTestTests(unittest.TestCase):
    def setUp(self):
        self.peer = RelayPeer()
        config = RelayConfig.from_dict({
            "port": "/dev/ttyS3", "baud": 38400, "slave": 1,
            "timeout_seconds": 1, "channels": 4,
        })
        self.relay = FourChannelRelay(self.peer, config)
        self.clock = FakeClock()

    def _run(self, channel, seconds, sensor=None, sleeper=None, records_path=None):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            run_actuator_test(self.relay, sensor or FakeSensor(), channel,
                              seconds, 0.5, records_path,
                              clock=self.clock.now,
                              sleeper=sleeper or self.clock.sleep)
        return output.getvalue()

    def test_pump_longer_than_old_limit_reports_pressure_and_closes(self):
        with tempfile.TemporaryDirectory() as temp:
            record = Path(temp) / "events.jsonl"
            output = self._run(1, 6.0, records_path=record)
            self.assertIn("-1.0", output)
            self.assertIn("Y1 已读回 OFF", output)
            self.assertEqual([struct.unpack(">H", item[2:4])[0] for item in self.peer.writes], [0, 0])
            self.assertEqual(self.relay.read_coils(), (False,) * 4)
            event = json.loads(record.read_text(encoding="utf-8").strip())
            self.assertEqual(event["result"], "completed")
            self.assertEqual(event["requested_seconds"], 6)
            self.assertTrue(event["off_confirmed"])
            self.assertGreater(event["samples"], 1)
            self.assertIsNotNone(event["time_to_stable_s"])

    def test_valve_uses_y2_only(self):
        output = self._run(2, 1.0)
        self.assertIn("排气阀", output)
        self.assertEqual([struct.unpack(">H", item[2:4])[0] for item in self.peer.writes], [1, 1])
        self.assertEqual(self.relay.read_coils(), (False,) * 4)

    def test_valve_zero_timing_is_recorded(self):
        with tempfile.TemporaryDirectory() as temp:
            record = Path(temp) / "events.jsonl"
            sensor = FakeSensor(values=(-50, -20, -3, 0, 0, 0))
            output = self._run(2, 2.0, sensor=sensor, records_path=record)
            self.assertIn("零压保持确认", output)
            event = json.loads(record.read_text(encoding="utf-8").strip())
            self.assertTrue(event["zero_measurement_valid"])
            self.assertIsNotNone(event["time_to_zero_first_s"])
            self.assertIsNotNone(event["time_to_zero_confirmed_s"])

    def test_single_pump_continues_sampling_after_off_until_zero(self):
        sensor = FakeSensor(values=(0, -10, -20, -20, -10, -3, 0, 0, 0))
        with tempfile.TemporaryDirectory() as temp:
            record = Path(temp) / "events.jsonl"
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                result = run_single_test(self.relay, sensor, 1, 1.0, 0, 0.5,
                                         records_path=record, cycle_id="single-pump",
                                         clock=self.clock.now, sleeper=self.clock.sleep)
            self.assertIn("Y1 已确认 OFF；继续观察压力", output.getvalue())
            self.assertIsNotNone(result["time_to_zero_confirmed_s"])
            self.assertEqual(self.relay.read_coils(), (False,) * 4)
            events = [json.loads(line) for line in record.read_text(encoding="utf-8").splitlines()]
            self.assertEqual([item["device"] for item in events], ["气泵", "气泵关闭后回压"])
            self.assertEqual([item["cycle_id"] for item in events], ["single-pump"] * 2)

    def test_single_valve_already_zero_at_off_still_confirms_zero(self):
        sensor = FakeSensor(values=(-30, -20, -3, 0, 0, 0, 0))
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            result = run_single_test(self.relay, sensor, 2, 1.0, 0, 0.5,
                                     clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertFalse(result["zero_measurement_valid"])
        self.assertIsNotNone(result["time_to_zero_confirmed_s"])
        self.assertIn("回零用时无效", output.getvalue())
        self.assertEqual(self.relay.read_coils(), (False,) * 4)

    def test_single_pump_release_timeout_does_not_leave_relay_on(self):
        sensor = FakeSensor(values=(0, -10, -20, -20, -20))
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(SensorError, "尚未确认零压"):
            run_single_test(self.relay, sensor, 1, 1.0, 1.0, 0.5,
                            clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(self.relay.read_coils(), (False,) * 4)

    def test_single_rejects_negative_release_limit_before_actuation(self):
        with self.assertRaisesRegex(SensorError, "回零观察上限"):
            run_single_test(self.relay, FakeSensor(), 1, 1.0, -1, 0.5,
                            clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(self.peer.writes, [])

    def test_pump_loop_repeats_only_after_zero_and_never_energizes_y2(self):
        one_cycle = [0, -10, -20, -30] + [-30] * 8 + [-20, -3, 0, 0]
        sensor = FakeSensor(values=tuple(one_cycle * 2))
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            results = run_pump_loop(self.relay, sensor, 2, 5, 10, 3, 0.5,
                                    clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(len(results), 2)
        self.assertEqual([item[0] for item in results], [1, 2])
        self.assertTrue(all(item[2] == -3.0 for item in results))
        self.assertIn("完成 2/2 次", output.getvalue())
        addresses = [struct.unpack(">H", item[2:4])[0] for item in self.peer.writes]
        self.assertEqual(addresses, [0, 0, 0, 0])
        self.assertEqual(self.relay.read_coils(), (False,) * 4)

    def test_pump_loop_stops_at_unstable_limit_without_next_cycle(self):
        sensor = FakeSensor(values=(0, -10, -20, -30, -40, -50, -60, -70))
        output = io.StringIO()
        with contextlib.redirect_stdout(output), self.assertRaisesRegex(SensorError, "仍未确认稳定压力"):
            run_pump_loop(self.relay, sensor, 10, 1, 3, 3, 0.5,
                          clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertIn("完成 0/10 次", output.getvalue())
        self.assertEqual(self.relay.read_coils(), (False,) * 4)
        self.assertEqual(len(self.peer.writes), 2)

    def test_pump_loop_stops_if_natural_release_does_not_reach_zero(self):
        sensor = FakeSensor(values=tuple([0, -10, -20, -30] + [-30] * 15))
        output = io.StringIO()
        with contextlib.redirect_stdout(output), self.assertRaisesRegex(SensorError, "第 1 次自然放气超时"):
            run_pump_loop(self.relay, sensor, 2, 5, 10, 1, 0.5,
                          clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertIn("完成 0/2 次", output.getvalue())
        self.assertEqual(self.relay.read_coils(), (False,) * 4)
        self.assertEqual(len(self.peer.writes), 2)

    def test_unlimited_run_ctrl_c_closes(self):
        def stop(_seconds):
            raise KeyboardInterrupt

        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(KeyboardInterrupt):
            run_actuator_test(self.relay, FakeSensor(), 1, 0, 0.5,
                              clock=self.clock.now, sleeper=stop)
        self.assertEqual(self.relay.read_coils(), (False,) * 4)

    def test_sensor_failure_closes_valve(self):
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(SensorError, "断线"):
            run_actuator_test(self.relay, FakeSensor(fail_after=1), 2, 3, 0.5,
                              clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(self.relay.read_coils(), (False,) * 4)

    def test_other_channel_already_on_prevents_action(self):
        self.peer.coils[0] = True
        with self.assertRaisesRegex(SensorError, "都为 OFF"):
            self._run(2, 2)
        self.assertEqual(self.peer.writes, [])

    def test_cycle_keeps_sampling_after_pump_off_until_vent_reaches_zero(self):
        sensor = FakeSensor(values=(0, -10, -20, -30, -30, -20, -3, 0, 0, 0))
        with tempfile.TemporaryDirectory() as temp:
            record = Path(temp) / "events.jsonl"
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                result = run_cycle_test(self.relay, sensor, 1.0, 0, 0.5,
                                        records_path=record, cycle_id="test-cycle",
                                        clock=self.clock.now, sleeper=self.clock.sleep)
            self.assertIn("Y1 已确认 OFF；开始排气阶段", output.getvalue())
            self.assertIn("已确认回到零压范围", output.getvalue())
            self.assertIsNotNone(result["time_to_zero_confirmed_s"])
            self.assertEqual([struct.unpack(">H", item[2:4])[0] for item in self.peer.writes],
                             [0, 0, 1, 1])
            self.assertEqual(self.relay.read_coils(), (False,) * 4)
            events = [json.loads(line) for line in record.read_text(encoding="utf-8").splitlines()]
            self.assertEqual(len(events), 2)
            self.assertEqual([item["cycle_id"] for item in events], ["test-cycle"] * 2)

    def test_cycle_sensor_failure_in_pump_phase_never_starts_valve(self):
        sensor = FakeSensor(fail_after=1)
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(SensorError, "断线"):
            run_cycle_test(self.relay, sensor, 1.0, 0, 0.5,
                           clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual([struct.unpack(">H", item[2:4])[0] for item in self.peer.writes], [0, 0])

    def test_cycle_vent_timeout_closes_valve_and_reports_incomplete(self):
        sensor = FakeSensor(values=(0, -10, -20, -30, -30, -20))
        with tempfile.TemporaryDirectory() as temp:
            record = Path(temp) / "events.jsonl"
            with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(SensorError, "尚未确认零压"):
                run_cycle_test(self.relay, sensor, 1.0, 1.0, 0.5,
                               records_path=record, clock=self.clock.now,
                               sleeper=self.clock.sleep)
            self.assertEqual(self.relay.read_coils(), (False,) * 4)
            events = [json.loads(line) for line in record.read_text(encoding="utf-8").splitlines()]
            self.assertEqual(events[1]["result"], "zero_timeout")

    def test_natural_cycle_keeps_both_outputs_off_during_release(self):
        sensor = FakeSensor(values=(0, -10, -20, -30, -30, -20, -15, -3, 0, 0))
        with tempfile.TemporaryDirectory() as temp:
            record = Path(temp) / "events.jsonl"
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                result = run_cycle_test(self.relay, sensor, 1.0, 0, 0.5,
                                        records_path=record, cycle_id="natural-cycle",
                                        release_mode="natural", clock=self.clock.now,
                                        sleeper=self.clock.sleep)
            self.assertIn("自然回零已确认", output.getvalue())
            self.assertIsNotNone(result["time_to_zero_confirmed_s"])
            self.assertEqual([struct.unpack(">H", item[2:4])[0] for item in self.peer.writes], [0, 0])
            self.assertEqual(self.relay.read_coils(), (False,) * 4)
            events = [json.loads(line) for line in record.read_text(encoding="utf-8").splitlines()]
            self.assertEqual(len(events), 2)
            self.assertEqual(events[1]["device"], "自然放气")
            self.assertIsNone(events[1]["channel"])
            self.assertEqual(events[1]["cycle_id"], "natural-cycle")

    def test_natural_cycle_timeout_never_energizes_y2(self):
        sensor = FakeSensor(values=(0, -10, -20, -30, -30, -25))
        with tempfile.TemporaryDirectory() as temp:
            record = Path(temp) / "events.jsonl"
            with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(SensorError, "尚未确认零压"):
                run_cycle_test(self.relay, sensor, 1.0, 1.0, 0.5,
                               records_path=record, release_mode="natural",
                               clock=self.clock.now, sleeper=self.clock.sleep)
            self.assertEqual([struct.unpack(">H", item[2:4])[0] for item in self.peer.writes], [0, 0])
            events = [json.loads(line) for line in record.read_text(encoding="utf-8").splitlines()]
            self.assertEqual(events[1]["result"], "zero_timeout")

    def test_overlap_energizes_y2_then_y1_and_closes_in_reverse_order(self):
        sensor = FakeSensor(values=(0, -10, -20, -30, -30, -20, -3, 0, 0, 0))
        with tempfile.TemporaryDirectory() as temp:
            record = Path(temp) / "events.jsonl"
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                result = run_overlap_test(self.relay, sensor, 1.0, 0, 0.5,
                                          records_path=record, cycle_id="overlap-cycle",
                                          clock=self.clock.now, sleeper=self.clock.sleep)
            self.assertIn("Y1/Y2 同时通电", output.getvalue())
            self.assertIsNotNone(result["time_to_zero_confirmed_s"])
            addresses = [struct.unpack(">H", item[2:4])[0] for item in self.peer.writes]
            values = [struct.unpack(">H", item[4:6])[0] for item in self.peer.writes]
            self.assertEqual(addresses, [1, 0, 0, 1])
            self.assertEqual(values, [0xFF00, 0xFF00, 0, 0])
            self.assertEqual(self.relay.read_coils(), (False,) * 4)
            events = [json.loads(line) for line in record.read_text(encoding="utf-8").splitlines()]
            self.assertEqual([item["cycle_id"] for item in events], ["overlap-cycle"] * 2)
            self.assertEqual(events[0]["channel"], [1, 2])

    def test_overlap_sensor_failure_attempts_both_off(self):
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(SensorError, "断线"):
            run_overlap_test(self.relay, FakeSensor(fail_after=1), 1.0, 0, 0.5,
                             clock=self.clock.now, sleeper=self.clock.sleep)
        addresses = [struct.unpack(">H", item[2:4])[0] for item in self.peer.writes]
        self.assertEqual(addresses, [1, 0, 0, 1])
        self.assertEqual(self.relay.read_coils(), (False,) * 4)

    def test_overlap_ctrl_c_attempts_both_off(self):
        def stop(_seconds):
            raise KeyboardInterrupt

        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(KeyboardInterrupt):
            run_overlap_test(self.relay, FakeSensor(), 10, 0, 0.5,
                             clock=self.clock.now, sleeper=stop)
        addresses = [struct.unpack(">H", item[2:4])[0] for item in self.peer.writes]
        self.assertEqual(addresses, [1, 0, 0, 1])
        self.assertEqual(self.relay.read_coils(), (False,) * 4)


if __name__ == "__main__":
    unittest.main()
