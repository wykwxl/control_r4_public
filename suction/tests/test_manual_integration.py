# 功能与用途：自动化回归：检查吸盘的手动吸盘客户端、后台与原有控制整合，用于板端或隔离测试环境中的功能验证。
"""Hardware-free contract checks. Not run on the affected Windows/WSL host."""
import json
from pathlib import Path
import tempfile
import unittest

from suction_app.manual_config import FEET, IDS, TEMPLATE, load_settings, selected_ids
from suction_app.manual_engine import ManualEngine
from suction_app.protocol import SensorError


class Relay:
    def __init__(self, coils=None):
        self.coils = list(coils or [False]*8)
        self.writes = []
        self.fail_channel = None
        self.version = 300

    def read_identity(self):
        return dict(address=1, baud=9600, version=self.version)

    def read_coils(self):
        return tuple(self.coils)

    def set_channel(self, channel, enabled):
        self.writes.append((channel, enabled))
        if channel == self.fail_channel:
            # A lost reply can occur after hardware already applied the write.
            self.coils[channel-1] = enabled
            raise SensorError('injected lost reply')
        self.coils[channel-1] = enabled


def engine(coils=None):
    settings = load_settings(TEMPLATE)
    relay = Relay(coils)
    return ManualEngine(relay, settings), relay


class ManualContract(unittest.TestCase):
    def test_sensor_ids_are_not_motor_joint_or_cup_numbers(self):
        self.assertEqual(selected_ids(['4', '16']), [4, 16])
        self.assertEqual(selected_ids(['all']), [4, 8, 12, 16])
        for bad in ([], ['1'], ['FL'], ['J4'], ['4', '4'], ['all', '4']):
            with self.assertRaises(SensorError):
                selected_ids(bad)

    def test_confirmed_physical_mapping(self):
        settings = load_settings(TEMPLATE)
        self.assertEqual(FEET, {4:'front_left', 8:'rear_right', 12:'front_right', 16:'rear_left'})
        self.assertEqual((settings.cups[8]['pump_channel'], settings.cups[16]['vent_channel']), (2, 8))

    def test_startup_reads_and_service_exit_do_not_change_outputs(self):
        before = [True, False, True, False, False, True, False, True]
        obj, relay = engine(before)
        obj.verify_identity();obj.refresh();obj.close()
        self.assertEqual(relay.writes, [])
        self.assertEqual(relay.coils, before)

    def test_pump_closes_only_selected_vent_before_start(self):
        before = [True, False, True, False, False, True, False, True]
        obj, relay = engine(before)
        obj.execute('pump', [16])
        self.assertEqual(relay.writes, [(8, False), (4, True)])
        self.assertEqual(relay.coils, [True, False, True, True, False, True, False, False])

    def test_vent_stops_selected_pump_before_opening_valve(self):
        obj, relay = engine([True, True, True, True, False, False, False, False])
        obj.execute('vent', [4])
        self.assertEqual(relay.writes, [(1, False), (5, True)])
        self.assertEqual(relay.coils, [False, True, True, True, True, False, False, False])

    def test_multi_vent_stops_all_selected_pumps_before_any_vent(self):
        obj, relay = engine([True, True, True, True, False, False, False, False])
        obj.execute('vent', [4, 12])
        self.assertEqual(relay.writes, [(1, False), (3, False), (5, True), (7, True)])
        self.assertEqual(relay.coils[1], True)
        self.assertEqual(relay.coils[3], True)

    def test_off_closes_outputs_without_opening_vent(self):
        obj, relay = engine([True, True, True, False, False, False, False, True])
        obj.execute('off', [8, 16])
        self.assertEqual(relay.writes, [(2, False), (8, False)])
        self.assertEqual(relay.coils[0], True)
        self.assertEqual(relay.coils[2], True)

    def test_write_failure_has_no_retry_or_all_off_cleanup(self):
        obj, relay = engine([True, True, True, True, False, False, False, False])
        relay.fail_channel = 5
        with self.assertRaises(SensorError):
            obj.execute('vent', [4])
        self.assertEqual(relay.writes, [(1, False), (5, True)])
        self.assertIsNone(obj.coils)
        self.assertEqual(relay.coils[1:4], [True, True, True])
        obj.refresh()
        self.assertTrue(obj.coils[4])

    def test_wrong_relay_identity_rejects_before_writes(self):
        obj, relay = engine()
        relay.version = 200
        with self.assertRaises(SensorError):
            obj.execute('pump', [4])
        self.assertEqual(relay.writes, [])

    def test_other_cup_changes_are_detected_not_overwritten(self):
        obj, relay = engine()
        original = relay.set_channel
        def changed(channel, enabled):
            original(channel, enabled)
            relay.coils[3] = True
        relay.set_channel = changed
        with self.assertRaises(SensorError):
            obj.execute('pump', [4])
        self.assertEqual(relay.writes, [(1, True)])
        self.assertTrue(relay.coils[3])

    def test_configuration_cannot_silently_swap_sensor_feet(self):
        raw = json.loads(TEMPLATE.read_text(encoding='utf-8'))
        raw['cups'][1]['foot'] = 'front_right'
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'manual.json'
            path.write_text(json.dumps(raw), encoding='utf-8')
            with self.assertRaises(SensorError):
                load_settings(path)

    def test_invalid_request_makes_no_writes(self):
        obj, relay = engine()
        for action, ids in (('walk', [4]), ('pump', []), ('pump', [1]), ('off', [4,4]), ('pump', [4.0]), ('pump', [[4]])):
            with self.assertRaises(SensorError):
                obj.execute(action, ids)
        self.assertEqual(relay.writes, [])


if __name__ == '__main__':
    unittest.main()
