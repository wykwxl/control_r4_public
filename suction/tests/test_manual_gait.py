# 功能与用途：自动化回归：检查吸盘的吸盘就绪提示与有效压力采样，用于板端或隔离测试环境中的功能验证。
"""Authored contract checks; not run on the affected Windows/WSL computer."""
import unittest

from suction_app.manual_config import IDS, TEMPLATE, load_settings
from suction_app.manual_engine import ManualEngine
from suction_app.manual_gait import ManualGaitMonitor, after_zero_seconds
from suction_app.protocol import SensorError


class Clock:
    def __init__(self):
        self.value = 0.0

    def now(self):
        return self.value


class Relay:
    def __init__(self, coils=None):
        self.coils = list(coils if coils is not None else [False]*8)
        self.writes = []
        self.fail_channel = None

    def read_identity(self):
        return dict(address=1, baud=9600, version=300)

    def read_coils(self):
        return tuple(self.coils)

    def set_channel(self, channel, enabled):
        self.writes.append((channel, enabled))
        self.coils[channel-1] = enabled
        if channel == self.fail_channel:
            raise SensorError('lost confirmation after output changed')


def make_engine(coils=None):
    relay = Relay(coils)
    return ManualEngine(relay, load_settings(TEMPLATE)), relay


def readings(stamp, pressure=0.0, valid=True, fresh=True):
    return {str(sid): dict(sample_at=stamp, pressure_kpa=pressure, valid=valid, fresh=fresh) for sid in IDS}


class GaitOutputs(unittest.TestCase):
    def test_first_selection_starts_other_three_pumps_before_vent(self):
        obj, relay = make_engine()
        result = obj.gait(4)
        self.assertEqual(relay.writes, [(2, True), (3, True), (4, True), (5, True)])
        self.assertEqual(relay.coils, [False, True, True, True, True, False, False, False])
        self.assertFalse(result['pressure_wait_before_handoff'])

    def test_handoff_restores_previous_before_releasing_next_without_sensor_reads(self):
        obj, relay = make_engine([False, True, True, True, True, False, False, False])
        obj.gait(8)
        self.assertEqual(relay.writes, [(5, False), (1, True), (2, False), (6, True)])
        self.assertEqual(relay.coils, [True, False, True, True, False, True, False, False])

    def test_each_selection_has_exactly_one_vent_and_three_pumps(self):
        obj, relay = make_engine()
        for sid in IDS:
            obj.gait(sid)
            self.assertEqual(relay.coils[:4], [other != sid for other in IDS])
            self.assertEqual(relay.coils[4:], [other == sid for other in IDS])
        obj.gait(4)  # Explicit wrap-around, no fixed sequence gate.
        self.assertEqual(relay.coils[:4], [False, True, True, True])

    def test_arbitrary_next_id_and_repeated_selection_do_not_pulse_held_outputs(self):
        obj, relay = make_engine()
        obj.gait(12)
        obj.gait(4)
        relay.writes.clear()
        obj.gait(4)
        self.assertEqual(relay.writes, [])

    def test_finish_restores_last_cup_and_leaves_all_pumps_running(self):
        obj, relay = make_engine([True, True, True, False, False, False, False, True])
        obj.gait('finish')
        self.assertEqual(relay.writes, [(8, False), (4, True)])
        obj.close()
        self.assertEqual(relay.coils, [True]*4+[False]*4)

    def test_failed_handoff_does_not_retry_or_turn_off_other_supports(self):
        obj, relay = make_engine([False, True, True, True, True, False, False, False])
        relay.fail_channel = 1
        with self.assertRaises(SensorError):
            obj.gait(8)
        self.assertEqual(relay.writes, [(5, False), (1, True)])
        self.assertEqual(relay.coils[1:4], [True]*3)
        self.assertIsNone(obj.coils)

    def test_invalid_target_never_writes(self):
        obj, relay = make_engine()
        for target in ('4', 'all', 1, 4.0, None, True):
            with self.assertRaises(SensorError):
                obj.gait(target)
        self.assertEqual(relay.writes, [])


class GaitReadiness(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.monitor = ManualGaitMonitor(self.clock.now)
        self.monitor.start(4, 'first', 2.0)

    def test_zero_confirmation_then_two_seconds_only_changes_display(self):
        self.assertFalse(self.monitor.snapshot(readings(0.1))['ready'])
        self.assertEqual(self.monitor.snapshot(readings(0.7))['phase'], 'settling')
        for stamp in (1.3, 1.9, 2.5):
            self.assertFalse(self.monitor.snapshot(readings(stamp))['ready'])
        result = self.monitor.snapshot(readings(2.8))
        self.assertTrue(result['ready'])
        self.assertTrue(result['valve_held_until_next_command'])
        self.assertFalse(result['automatic_leg_motion'])

    def test_pre_command_sample_and_repeated_cached_sample_cannot_complete_timer(self):
        self.assertEqual(self.monitor.snapshot(readings(0.0))['phase'], 'waiting_zero')
        self.monitor.snapshot(readings(0.1))
        self.clock.value = 20
        self.assertFalse(self.monitor.snapshot(readings(0.1))['ready'])

    def test_loss_of_zero_resets_confirmation_and_extra_wait(self):
        self.monitor.snapshot(readings(0.1))
        self.monitor.snapshot(readings(0.7))
        self.assertEqual(self.monitor.snapshot(readings(1.0, -1))['phase'], 'waiting_zero')
        self.assertEqual(self.monitor.snapshot(readings(1.3))['phase'], 'confirming_zero')

    def test_stale_pressure_or_wrong_relay_state_invalidates_ready(self):
        for stamp in (0.1, 0.7, 1.3, 1.9, 2.5, 2.8):
            result = self.monitor.snapshot(readings(stamp))
        self.assertTrue(result['ready'])
        self.assertFalse(self.monitor.snapshot(readings(3, fresh=False))['ready'])
        self.assertEqual(self.monitor.snapshot(readings(3.1), relay_ok=False)['phase'], 'unavailable')

    def test_sampling_gap_and_new_selection_require_new_confirmation(self):
        self.monitor.snapshot(readings(0.1))
        self.monitor.snapshot(readings(0.7))
        self.assertEqual(self.monitor.snapshot(readings(5.0))['phase'], 'confirming_zero')
        self.clock.value = 5.1
        self.monitor.start(8, 'next')
        result = self.monitor.snapshot(readings(5.0))
        self.assertEqual(result['target_id'], 8)
        self.assertFalse(result['ready'])

    def test_finish_and_manual_override_clear_selected_leg(self):
        self.monitor.start('finish', 'done')
        self.assertEqual(self.monitor.snapshot({})['phase'], 'all_pumping')
        self.monitor.invalidate('manual command')
        self.assertIsNone(self.monitor.snapshot({})['target_id'])

    def test_wait_parameter_cannot_be_negative_nonfinite_or_boolean(self):
        self.assertEqual(after_zero_seconds(2), 2.0)
        for value in (-1, float('inf'), float('nan'), True, '2', 61):
            with self.assertRaises(SensorError):
                after_zero_seconds(value)


if __name__ == '__main__':
    unittest.main()
