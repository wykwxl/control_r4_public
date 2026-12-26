# 功能与用途：自动化回归：检查吸盘的人工吸盘交接时的排气保持和步骤推进，用于板端或隔离测试环境中的功能验证。
"""Overlapping gait holds the current vent ON until the next command."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from suction_app.config import load_config
from suction_app.four_cup import selected_cup
from suction_app.gait_overlap import run_gait_step
from suction_app.protocol import SensorError


class Clock:
    def __init__(self):
        self.value = 0.0

    def now(self):
        return self.value

    def sleep(self, seconds):
        self.value += seconds


class Relay:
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


class Sensor:
    def __init__(self, slave, relay):
        self.slave = slave
        self.relay = relay

    def read(self, address):
        assert address == 0x0015
        return [1]

    def read_pressure_raw(self):
        channel = self.slave // 4
        return -300 & 0xFFFF if self.relay.coils[channel - 1] else 0


class GaitTests(unittest.TestCase):
    def setUp(self):
        config = load_config(Path(__file__).resolve().parents[1])
        self.cups = {slave: selected_cup(config, slave // 4)
                     for slave in (4, 8, 12, 16)}
        self.relay = Relay()
        self.sensors = {slave: Sensor(slave, self.relay)
                        for slave in self.cups}
        self.clock = Clock()

    def run_step(self, step):
        with contextlib.redirect_stdout(io.StringIO()):
            return run_gait_step(
                self.relay, self.sensors, self.cups, step,
                interval=0.5,
                clock=self.clock.now, sleeper=self.clock.sleep)

    def test_all_steps_keep_three_pumps_on_and_finish_with_four(self):
        for step, off_slave in ((4, 4), (8, 8), (12, 12), (16, 16)):
            self.run_step(step)
            self.assertEqual(tuple(self.relay.coils[:4]),
                             tuple(slave != off_slave for slave in (4, 8, 12, 16)))
            self.assertEqual(tuple(self.relay.coils[4:]),
                             tuple(slave == off_slave for slave in (4, 8, 12, 16)))
        self.run_step("finish")
        self.assertTrue(all(self.relay.coils[:4]))
        self.assertFalse(any(self.relay.coils[4:]))
        self.run_step("stop")
        self.assertFalse(any(self.relay.coils))

    def test_wrong_stage_refuses_to_switch(self):
        with self.assertRaisesRegex(SensorError, "步进状态不符"):
            self.run_step(8)
        self.assertEqual(self.relay.history, [])

    def test_support_timeout_keeps_pumps_on_and_allows_retry(self):
        with contextlib.redirect_stdout(io.StringIO()), \
                self.assertRaisesRegex(SensorError, "初始三杯未达到"):
            run_gait_step(self.relay, self.sensors, self.cups, 4,
                          support_kpa=-40, support_max_seconds=1,
                          interval=0.5, clock=self.clock.now,
                          sleeper=self.clock.sleep)
        self.assertEqual(tuple(self.relay.coils[:4]), (False, True, True, True))
        self.run_step(4)
        self.assertEqual(tuple(self.relay.coils[:4]), (False, True, True, True))

    def test_existing_support_pressure_loss_blocks_next_step(self):
        class LossSensor(Sensor):
            def read_pressure_raw(self):
                return 0 if self.relay.coils[4] else super().read_pressure_raw()
        self.run_step(4)
        self.sensors[12] = LossSensor(12, self.relay)
        before = list(self.relay.history)
        with contextlib.redirect_stdout(io.StringIO()), \
                self.assertRaisesRegex(SensorError, "既有支撑杯"):
            run_gait_step(self.relay, self.sensors, self.cups, 8,
                          interval=0.5, clock=self.clock.now,
                          sleeper=self.clock.sleep)
        self.assertEqual(tuple(self.relay.coils[:4]), (False, True, True, True))
        self.assertTrue(self.relay.coils[4])
        self.assertEqual(self.relay.history, before)

    def test_first_step_can_start_with_all_four_pumps_on(self):
        for channel in range(1, 5):
            self.relay.coils[channel - 1] = True
        self.run_step(4)
        self.assertEqual(tuple(self.relay.coils[:4]), (False, True, True, True))
        off_pump = self.relay.history.index((1, False))
        on_valve = self.relay.history.index((5, True))
        self.assertLess(off_pump, on_valve)

    def test_next_step_closes_previous_vent_and_releases_next_without_waiting(self):
        self.run_step(4)
        before = len(self.relay.history)
        self.run_step(8)
        self.assertEqual(self.relay.history[before:before + 4],
                         [(5, False), (1, True), (2, False), (6, True)])
        self.assertEqual(tuple(self.relay.coils[4:]),
                         (False, True, False, False))

    def test_switch_records_pump_stability_and_vent_zero_without_closing_valve(self):
        self.run_step(4)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gait_steps.jsonl"
            with contextlib.redirect_stdout(io.StringIO()):
                result = run_gait_step(
                    self.relay, self.sensors, self.cups, 8,
                    interval=0.5, records_path=path,
                    clock=self.clock.now, sleeper=self.clock.sleep)
            metrics = result["measurement"]
            self.assertEqual(metrics["pump_id"], 4)
            self.assertEqual(metrics["vent_id"], 8)
            self.assertEqual(metrics["pump"]["stable_pressure_kpa"], -30.0)
            self.assertGreaterEqual(metrics["pump"]["time_to_stable_s"], 1.5)
            self.assertTrue(metrics["vent"]["zero_measurement_valid"])
            self.assertIsNotNone(metrics["vent"]["time_to_zero_confirmed_s"])
            self.assertTrue(self.relay.coils[5])  # CH6 stays ON after command.
            self.assertTrue(self.relay.coils[0])  # CH1 keeps pumping.
            record = json.loads(path.read_text(encoding="utf-8").strip())
            self.assertEqual(record["measurement"], metrics)

    def test_measurement_timeout_keeps_switched_outputs_and_records_null(self):
        self.run_step(4)
        class UnstableSensor(Sensor):
            def read_pressure_raw(self):
                return int(-100 - self.relay_clock.now() * 10) & 0xFFFF
        sensor = UnstableSensor(4, self.relay)
        sensor.relay_clock = self.clock
        self.sensors[4] = sensor
        with contextlib.redirect_stdout(io.StringIO()):
            result = run_gait_step(
                self.relay, self.sensors, self.cups, 8,
                interval=0.5, measure_max_seconds=2,
                clock=self.clock.now, sleeper=self.clock.sleep)
        self.assertIsNone(result["measurement"]["pump"]["time_to_stable_s"])
        self.assertTrue(self.relay.coils[5])
        self.assertFalse(self.relay.coils[1])


if __name__ == "__main__":
    unittest.main()
