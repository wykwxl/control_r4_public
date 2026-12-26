# 功能与用途：自动化回归：检查吸盘的抽气、补气、排气和故障状态转换，用于板端或隔离测试环境中的功能验证。
"""State transitions for suction, top-up, release, and faults."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from suction_app.control_runtime import PressureControlRuntime
from suction_app.paths import ProjectPaths
from suction_app.protocol import SensorError
from suction_app.suction_logic import ControlSettings, SuctionLogic


def settings():
    return ControlSettings.from_dict({
        "attach_kpa": -60,
        "restart_kpa": -50,
        "release_kpa": -2,
        "attach_stable_seconds": 1,
        "release_stable_seconds": 1,
        "suction_timeout_seconds": 30,
        "thresholds_confirmed": False,
    })


class SuctionLogicTests(unittest.TestCase):
    def test_attach_hold_top_up_and_release(self):
        logic = SuctionLogic(settings())
        logic.sample(0, 0)
        self.assertEqual(logic.state, "IDLE")
        logic.command("suction", 1)
        self.assertEqual(logic.outputs, {"pump": True, "vent": False})
        logic.sample(-60, 2)
        logic.sample(-61, 2.5)
        self.assertEqual(logic.state, "EVACUATING")
        logic.sample(-61, 3)
        self.assertEqual(logic.state, "HOLDING")
        self.assertEqual(logic.outputs, {"pump": False, "vent": False})
        logic.sample(-55, 4)
        self.assertEqual(logic.state, "HOLDING")
        logic.sample(-50, 5)
        self.assertEqual(logic.state, "EVACUATING")
        logic.command("release", 5.1)
        self.assertEqual(logic.outputs, {"pump": False, "vent": True})
        logic.sample(-3, 6)
        logic.sample(-1.9, 7)
        self.assertEqual(logic.state, "RELEASING")
        logic.sample(0, 8)
        self.assertEqual(logic.state, "IDLE")
        self.assertEqual(logic.outputs, {"pump": False, "vent": False})

    def test_pressure_alone_never_releases(self):
        logic = SuctionLogic(settings())
        for pressure, now in [(-60, 0), (0, 1), (-80, 2)]:
            logic.sample(pressure, now)
        self.assertEqual(logic.state, "IDLE")
        self.assertFalse(logic.outputs["vent"])

    def test_timeout_fault_and_manual_reset(self):
        logic = SuctionLogic(settings())
        logic.command("suction", 0)
        logic.sample(-30, 30)
        self.assertEqual(logic.state, "FAULT")
        self.assertEqual(logic.outputs, {"pump": False, "vent": False})
        with self.assertRaises(SensorError):
            logic.command("release", 31)
        logic.command("reset", 32)
        self.assertEqual(logic.state, "IDLE")

    def test_invalid_thresholds(self):
        data = dict(
            attach_kpa=-50, restart_kpa=-60, release_kpa=-2,
            attach_stable_seconds=1, release_stable_seconds=1,
            suction_timeout_seconds=30, thresholds_confirmed=False,
        )
        with self.assertRaises(SensorError):
            ControlSettings.from_dict(data)

    def test_runtime_reads_sensor_and_logs_transitions_only(self):
        class Sensor:
            def read(self, register):
                self_test.assertEqual(register, 0x0015)
                return [1]

            def read_pressure_raw(self):
                return -600 & 0xFFFF

        self_test = self
        values = settings().__dict__.copy()
        values["attach_stable_seconds"] = 0
        with tempfile.TemporaryDirectory() as directory:
            paths = ProjectPaths(Path(directory))
            paths.ensure()
            runtime = PressureControlRuntime(Sensor(), ControlSettings.from_dict(values), paths, 0.5)
            with contextlib.redirect_stdout(io.StringIO()), patch(
                "suction_app.control_runtime.select.select", return_value=([], [], [])
            ), patch("suction_app.control_runtime.time.sleep"):
                runtime.run(start=True, count=2)
            events = [json.loads(line) for line in runtime.event_path.read_text(encoding="utf-8").splitlines()]
        self.assertEqual([item["state"] for item in events], ["EVACUATING", "HOLDING"])
        self.assertTrue(all(item["output_mode"] == "preview" for item in events))


if __name__ == "__main__":
    unittest.main()
