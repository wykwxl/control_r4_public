# 功能与用途：自动化回归：检查吸盘的单杯泵阀常开接线及压力试验流程，用于板端或隔离测试环境中的功能验证。
"""Physical pump/valve behavior with both loads on NO contacts."""
import contextlib
import io
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from suction_app.config import load_config
from suction_app.four_cup import run_cup_cycle, selected_cup
from suction_app.isolated_actuator import run_isolated_actuator
from suction_app.multi_cup import run_all_cups
from suction_app.protocol import SensorError


class FakeClock:
    def __init__(self):
        self.value = 0.0

    def now(self):
        return self.value

    def sleep(self, seconds):
        self.value += seconds


class FakeRelay:
    def __init__(self):
        self.config = SimpleNamespace(slave=1, baud=9600)
        self.coils = [False] * 8
        self.history = []

    def read_identity(self):
        return {"address": 1, "baud": 9600}

    def read_coils(self):
        return tuple(self.coils)

    def set_channel(self, channel, enabled):
        self.coils[channel - 1] = enabled
        self.history.append((channel, enabled))


class FakeSensor:
    def __init__(self, values, fail_after=None, slave=None):
        self.values = values
        self.count = 0
        self.fail_after = fail_after
        self.slave = slave

    def read(self, address):
        assert address == 0x0015
        return [1]

    def read_pressure_raw(self):
        if self.fail_after is not None and self.count >= self.fail_after:
            raise SensorError("模拟压力传感器断线")
        value = self.values[min(self.count, len(self.values) - 1)]
        self.count += 1
        return value & 0xFFFF


class FourCupTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(Path(__file__).resolve().parents[1])
        self.relay = FakeRelay()
        self.clock = FakeClock()

    def test_all_four_mappings_follow_actual_contacts(self):
        for number, slave in enumerate((4, 8, 12, 16), 1):
            cup = selected_cup(self.config, number)
            self.assertEqual((cup["sensor_slave"], cup["pump_channel"], cup["vent_channel"],
                              cup["pump_contact"], cup["vent_contact"]),
                             (slave, number, number + 4, "NO", "NO"))

    def test_suction_then_release_uses_direct_valve_relay(self):
        sensor = FakeSensor((0, -10, -20, -30, -20, -3, 0, 0, 0))
        cup = selected_cup(self.config, 1)
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as temp, contextlib.redirect_stdout(output):
            record = Path(temp) / "cycles.jsonl"
            result = run_cup_cycle(self.relay, sensor, cup, 1.0, 0, 3, 0.5,
                                   records_path=record, clock=self.clock.now,
                                   sleeper=self.clock.sleep)
            self.assertTrue(record.exists())
        self.assertEqual(result["result"], "completed")
        self.assertEqual(self.relay.history[:5], [(5, False), (1, True), (1, False),
                                                   (5, True), (5, False)])
        self.assertFalse(self.relay.coils[0])
        self.assertFalse(self.relay.coils[4])
        self.assertIn("泵=通电  阀=断电", output.getvalue())
        self.assertIn("泵=断电  阀=通电", output.getvalue())

    def test_sensor_failure_stops_pump_and_closes_valve(self):
        sensor = FakeSensor((0, -10), fail_after=1)
        cup = selected_cup(self.config, 2)
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(SensorError, "断线"):
            run_cup_cycle(self.relay, sensor, cup, 5, 0, 3, 0.5,
                          clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(self.relay.history[:2], [(6, False), (2, True)])
        self.assertFalse(self.relay.coils[1])
        self.assertFalse(self.relay.coils[5])

    def test_sensor_preflight_failure_never_switches_relay(self):
        sensor = FakeSensor((0,))
        cup = selected_cup(self.config, 1)
        with patch.object(sensor, "read", side_effect=SensorError("总线乱码")), \
                self.assertRaisesRegex(SensorError, "未切换泵阀"):
            run_cup_cycle(self.relay, sensor, cup, 2, 0, 3, 0.5,
                          clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(self.relay.history, [])

    def test_four_cups_stop_all_pumps_before_venting_and_close_at_zero(self):
        cups = [selected_cup(self.config, number) for number in range(1, 5)]
        sensors = {number: FakeSensor((0, -10, -20, -30, -3, 0, 0, 0),
                                      slave=number * 4)
                   for number in range(1, 5)}
        with tempfile.TemporaryDirectory() as temp, contextlib.redirect_stdout(io.StringIO()):
            record = Path(temp) / "cycles.jsonl"
            result = run_all_cups(self.relay, sensors, cups, 1, 0, 3, 0.5,
                                  records_path=record, clock=self.clock.now,
                                  sleeper=self.clock.sleep)
            self.assertTrue(record.exists())
        self.assertEqual(result["result"], "completed")
        self.assertEqual(self.relay.history[:16],
                         [(channel, False) for channel in range(5, 9)] +
                         [(channel, True) for channel in range(1, 5)] +
                         [(channel, False) for channel in range(1, 5)] +
                         [(channel, True) for channel in range(5, 9)])
        self.assertTrue(all(not coil for coil in self.relay.coils))

    def test_four_cup_preflight_failure_never_switches_relay(self):
        cups = [selected_cup(self.config, number) for number in range(1, 5)]
        sensors = {number: FakeSensor((0,), slave=number * 4)
                   for number in range(1, 5)}
        with patch.object(sensors[3], "read", side_effect=SensorError("总线乱码")), \
                self.assertRaisesRegex(SensorError, "未切换任何泵阀"):
            run_all_cups(self.relay, sensors, cups, 20, 0, 30, 0.3,
                         clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(self.relay.history, [])

    def test_four_cup_sensor_failure_turns_every_channel_off(self):
        cups = [selected_cup(self.config, number) for number in range(1, 5)]
        sensors = {number: FakeSensor((0, -10, -20), slave=number * 4)
                   for number in range(1, 5)}
        sensors[3].fail_after = 1
        with contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()), \
                self.assertRaisesRegex(SensorError, "断线"):
            run_all_cups(self.relay, sensors, cups, 20, 0, 30, 0.3,
                         clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertTrue(all(not coil for coil in self.relay.coils))

    def test_four_cup_closes_each_valve_when_its_own_pressure_returns(self):
        cups = [selected_cup(self.config, number) for number in range(1, 5)]
        sensors = {number: FakeSensor((0, -10, -20, -30, -3, -3, 0, 0, 0, 0),
                                      slave=number * 4)
                   for number in range(1, 5)}
        sensors[1] = FakeSensor((0, -10, -20, -30, 0, 0, 0, 0, 0), slave=4)
        with contextlib.redirect_stdout(io.StringIO()):
            result = run_all_cups(self.relay, sensors, cups, 1, 0, 5, 0.5,
                                  clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(result["result"], "completed")
        release_history = self.relay.history[16:]
        self.assertLess(release_history.index((5, False)),
                        release_history.index((6, False)))

    def test_pump_only_does_not_switch_valve(self):
        cup = selected_cup(self.config, 1)
        sensor = FakeSensor((0, -10, -20, -30, -3, 0, 0, 0), slave=4)
        with contextlib.redirect_stdout(io.StringIO()):
            result = run_isolated_actuator(
                self.relay, sensor, cup, "pump", 1, 3, 0.5,
                clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(result["result"], "completed")
        self.assertTrue(all(channel == 1 for channel, _ in self.relay.history))
        self.assertFalse(self.relay.coils[0])

    def test_valve_only_does_not_switch_pump(self):
        cup = selected_cup(self.config, 2)
        sensor = FakeSensor((-30, -3, 0, 0, 0, 0), slave=8)
        with contextlib.redirect_stdout(io.StringIO()):
            result = run_isolated_actuator(
                self.relay, sensor, cup, "valve", 1, 3, 0.5,
                clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(result["result"], "completed")
        self.assertTrue(all(channel == 6 for channel, _ in self.relay.history))
        self.assertFalse(self.relay.coils[5])

    def test_isolated_sensor_preflight_failure_never_switches_output(self):
        cup = selected_cup(self.config, 3)
        sensor = FakeSensor((0,), slave=12)
        with patch.object(sensor, "read", side_effect=SensorError("断线")), \
                self.assertRaisesRegex(SensorError, "未切换输出"):
            run_isolated_actuator(
                self.relay, sensor, cup, "pump", 1, 3, 0.5,
                clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertEqual(self.relay.history, [])


if __name__ == "__main__":
    unittest.main()
