# 功能与用途：自动化回归：检查吸盘的抽排气压力里程碑和计时定义，用于板端或隔离测试环境中的功能验证。
"""Pressure milestone definitions used for later suction/release tuning."""
import unittest

from suction_app.protocol import SensorError
from suction_app.timing_metrics import PressureMilestones, TimingSettings


class TimingMetricTests(unittest.TestCase):
    def setUp(self):
        self.settings = TimingSettings.from_dict({
            "pump_min_drop_kpa": 1.0,
            "pump_stable_band_kpa": 0.5,
            "pump_stable_window_seconds": 1.5,
            "zero_tolerance_kpa": 0.5,
            "zero_stable_seconds": 0.6,
        })

    def test_pump_requires_drop_and_stable_window(self):
        metric = PressureMilestones(1, 0.0, self.settings)
        for at, pressure in ((0, 0), (0.3, -0.2), (0.6, -2), (0.9, -6),
                             (1.2, -10), (1.5, -10.1), (1.8, -9.9),
                             (2.1, -10), (2.4, -10), (2.7, -10)):
            metric.feed(at, pressure, int(pressure * 10) & 0xFFFF)
        self.assertEqual(metric.summary()["time_to_stable_s"], 2.7)
        self.assertAlmostEqual(metric.summary()["stable_pressure_kpa"], -10.0)
        metric.feed(3.0, -20.0, -200 & 0xFFFF)
        self.assertIsNone(metric.summary()["time_to_stable_s"])

    def test_valve_first_zero_and_confirmed_zero_are_separate(self):
        metric = PressureMilestones(2, -20.0, self.settings)
        for at, pressure, raw in ((0, -20, -200), (0.3, -1, -10),
                                  (0.6, -0.3, -3), (0.9, 0.1, 1),
                                  (1.2, 0, 0)):
            metric.feed(at, pressure, raw & 0xFFFF)
        result = metric.summary()
        self.assertTrue(result["zero_measurement_valid"])
        self.assertEqual(result["time_to_zero_first_s"], 0.6)
        self.assertEqual(result["time_to_zero_confirmed_s"], 1.2)
        self.assertEqual(result["time_to_exact_zero_first_s"], 1.2)

    def test_no_initial_vacuum_invalidates_vent_time(self):
        metric = PressureMilestones(2, 0.1, self.settings)
        metric.feed(0, 0, 0)
        self.assertFalse(metric.summary()["zero_measurement_valid"])
        self.assertIsNone(metric.summary()["time_to_zero_confirmed_s"])

    def test_zero_first_entry_survives_a_brief_excursion(self):
        metric = PressureMilestones(2, -10.0, self.settings)
        for at, pressure in ((0, -1), (0.3, -0.4), (0.6, -0.8),
                             (0.9, -0.3), (1.2, -0.2), (1.5, 0.0)):
            metric.feed(at, pressure, int(pressure * 10) & 0xFFFF)
        self.assertEqual(metric.summary()["time_to_zero_first_s"], 0.3)
        self.assertEqual(metric.summary()["time_to_zero_confirmed_s"], 1.5)

    def test_bad_timing_config_is_rejected(self):
        with self.assertRaises(SensorError):
            TimingSettings.from_dict({"pump_stable_window_seconds": 0})


if __name__ == "__main__":
    unittest.main()
