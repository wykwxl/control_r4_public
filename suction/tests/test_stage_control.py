# 功能与用途：自动化回归：检查吸盘的单足吸盘准备、排气、重抽及故障状态机，用于板端或隔离测试环境中的功能验证。
"""Board-only, hardware-free contracts for the stage-2 suction controller."""
import json
from pathlib import Path
import tempfile
import unittest

from suction_app.manual_config import IDS, TEMPLATE, load_settings
from suction_app.manual_engine import ManualEngine
from suction_app.protocol import SensorError
from suction_app.stage_control import POLICY_PATH, SuctionStageController, load_policy


class Clock:
    def __init__(self):
        self.value = 0.

    def now(self):
        return self.value


class Relay:
    def __init__(self):
        self.coils = [False]*8
        self.writes = []
        self.fail_channel = None
        self.after_write = None

    def read_identity(self):
        return dict(address=1, baud=9600, version=300)

    def read_coils(self):
        return tuple(self.coils)

    def set_channel(self, channel, enabled):
        self.writes.append((channel, enabled))
        self.coils[channel-1] = enabled
        if self.after_write:
            self.after_write(channel, enabled)
        if channel == self.fail_channel:
            raise SensorError('injected lost reply after output changed')


class StageControl(unittest.TestCase):
    def setUp(self):
        self.clock, self.relay = Clock(), Relay()
        self.engine = ManualEngine(self.relay, load_settings(TEMPLATE), self.clock.now)
        self.engine.verify_identity();self.engine.refresh()
        self.control = SuctionStageController(self.engine, load_policy(), self.clock.now, 'test-service')
        self.readings = {}
        self.sample(0, 0.)

    def sample(self, delta, pressure=-25., overrides=None):
        self.clock.value += delta
        self.readings = {str(sid):dict(sample_at=self.clock.value, pressure_kpa=pressure, valid=True, fresh=True) for sid in IDS}
        for sid, values in (overrides or {}).items():
            self.readings[str(sid)].update(values)
        self.engine.refresh()
        return self.control.snapshot(self.readings)

    def state(self):
        return self.control.snapshot(self.readings)

    def request(self, command, ids=None):
        state = self.state()
        return dict(request_id='request-'+str(self.control.command_seq+1), stage_command=command,
                    ids=list(IDS) if command == 'prepare' else ids or [],
                    stage_session=state['session'], stage_run=state['run'],
                    stage_state_revision=state['state_revision'], stage_policy_sha256=state['policy_sha256'])

    def act(self, command, ids=None):
        return self.control.command(self.request(command, ids), lambda:self.readings)

    def attached(self):
        self.act('prepare')
        self.sample(.1)
        result = self.sample(.3)
        self.assertTrue(result['body_ready'])
        return result

    def test_startup_cancel_and_service_exit_never_write_outputs(self):
        self.assertFalse(self.state()['active']);self.assertEqual(self.relay.writes, [])
        self.act('prepare');before = list(self.relay.writes)
        self.act('cancel');self.engine.close()
        self.assertEqual(self.relay.writes, before)
        self.assertEqual(self.relay.coils, [True]*4+[False]*4)
        self.assertFalse(self.state()['body_ready'])

    def test_reaching_twenty_kpa_keeps_pumps_running_without_forced_one_second_wait(self):
        self.attached();before = list(self.relay.writes)
        for _ in range(12):
            self.assertTrue(self.sample(.3)['body_ready'])
        self.assertEqual(self.relay.writes, before)
        self.assertEqual(self.relay.coils, [True]*4+[False]*4)
        self.assertFalse(self.state()['motor_control'])

    def test_initial_attachment_still_requires_twenty_then_holds_its_permit(self):
        self.act('prepare')
        self.assertFalse(self.sample(.1, 25)['body_ready'])
        self.assertFalse(self.sample(.3, 25)['body_ready'])
        self.assertFalse(self.sample(.3, -19.9)['body_ready'])
        self.sample(.3, -20.)
        self.assertTrue(self.sample(.3, -20.)['body_ready'])
        self.assertTrue(self.sample(.3, -19.9)['body_ready'])

    def test_confirmed_pump_pressure_changes_keep_permission_revision_and_outputs(self):
        ready = self.attached()
        revision, writes = ready['state_revision'], list(self.relay.writes)
        self.assertFalse(ready['parameters']['attach_hold_pressure_check_enabled'])
        for pressure in (-19.9, -10., 0., .6, 30.):
            with self.subTest(pressure=pressure):
                state = self.sample(.3, overrides={16:dict(pressure_kpa=pressure)})
                self.assertTrue(state['body_ready'])
                self.assertTrue(state['cups']['16']['ready'])
                self.assertEqual(state['state_revision'], revision)
                self.assertEqual(state['cups']['16']['pressure_kpa'], pressure)
        self.assertEqual(self.relay.writes, writes)
        self.assertEqual(self.relay.coils, [True]*4+[False]*4)

    def test_new_attach_request_cannot_inherit_the_previous_pump_confirmation(self):
        self.attached();self.act('release', [4])
        for _ in range(4):self.sample(.3, overrides={4:dict(pressure_kpa=0.)})
        self.assertTrue(self.state()['swing_ready'])
        self.assertTrue(self.sample(.3, overrides={4:dict(pressure_kpa=-1.2)})['swing_ready'])
        self.act('attach', [4])
        self.assertFalse(self.sample(.1, overrides={4:dict(pressure_kpa=-19.9)})['body_ready'])
        self.assertFalse(self.sample(.3, overrides={4:dict(pressure_kpa=-19.9)})['body_ready'])
        self.assertFalse(self.sample(.3, overrides={4:dict(pressure_kpa=-20.)})['body_ready'])
        self.assertTrue(self.sample(.3, overrides={4:dict(pressure_kpa=-20.)})['body_ready'])

    def test_invalid_pressure_still_withdraws_a_confirmed_pump_permit(self):
        self.attached()
        for pressure in (float('nan'), float('inf'), 102.):
            with self.subTest(pressure=pressure):
                self.assertFalse(self.sample(.3, overrides={16:dict(pressure_kpa=pressure)})['body_ready'])
                self.sample(.3)
                self.assertTrue(self.sample(.3)['body_ready'])

    def test_cached_and_pre_command_samples_do_not_advance_confirmation(self):
        self.act('prepare')
        self.assertFalse(self.state()['body_ready'])
        self.sample(.1)
        self.clock.value += .4;self.engine.refresh()
        self.assertFalse(self.state()['body_ready'])
        self.assertTrue(self.sample(0)['body_ready'])

    def test_release_requires_minimum_time_and_new_zero_sample_and_keeps_valve_on(self):
        self.attached();self.act('release', [4])
        confirmed = self.clock.value
        self.assertEqual(self.relay.coils, [False,True,True,True,True,False,False,False])
        self.sample(.1, overrides={4:dict(pressure_kpa=0.)})
        self.assertFalse(self.sample(.3, overrides={4:dict(pressure_kpa=0.)})['swing_ready'])
        self.clock.value = confirmed+1.2;self.engine.refresh()
        self.assertFalse(self.state()['swing_ready'], 'cached zero completed minimum timer')
        ready = self.sample(0, overrides={4:dict(pressure_kpa=.2)})
        self.assertTrue(ready['swing_ready']);self.assertFalse(ready['body_ready'])
        before = list(self.relay.writes)
        for _ in range(4):self.sample(.3, overrides={4:dict(pressure_kpa=0.)})
        self.assertEqual(self.relay.writes, before)
        self.assertTrue(self.relay.coils[4])

    def test_next_foot_cannot_release_until_previous_foot_is_attached_again(self):
        self.attached();self.act('release', [4]);before = list(self.relay.writes)
        with self.assertRaises(SensorError):self.act('release', [8])
        self.assertEqual(self.relay.writes, before)
        self.act('attach', [4])
        with self.assertRaises(SensorError):self.act('release', [8])
        self.sample(.1);self.sample(.3)
        self.assertTrue(self.state()['body_ready'])
        self.assertFalse(any(self.relay.coils[4:]), 'restoring foot automatically vented the next one')
        self.act('release', [8])
        self.assertEqual(self.relay.coils, [True,False,True,True,False,True,False,False])

    def test_full_four_foot_suction_sequence_has_no_automatic_handoff_or_motor_calls(self):
        self.attached()
        for sid in IDS:
            self.act('release', [sid])
            for _ in range(4):self.sample(.3, overrides={sid:dict(pressure_kpa=0.)})
            self.assertTrue(self.state()['swing_ready'])
            writes = list(self.relay.writes)
            self.state();self.state()
            self.assertEqual(self.relay.writes, writes)
            self.act('attach', [sid]);self.sample(.1);self.sample(.3)
            self.assertTrue(self.state()['body_ready'])
        self.assertEqual(self.relay.coils, [True]*4+[False]*4)

    def test_stale_pressure_relay_or_failed_sensor_withdraws_readiness(self):
        self.attached()
        self.assertFalse(self.sample(.3, overrides={4:dict(valid=False)})['body_ready'])
        self.sample(.3);self.sample(.3)
        self.assertTrue(self.state()['body_ready'])
        self.clock.value += 1.3
        self.assertFalse(self.state()['body_ready'])
        self.engine.refresh()
        self.assertFalse(self.state()['body_ready'], 'stale pressure accepted after relay recovered')
        self.sample(0);self.assertTrue(self.sample(.3)['body_ready'])

    def test_pending_timeout_latches_and_never_stops_pumps_or_automatically_recovers(self):
        self.act('prepare');before = list(self.relay.writes)
        self.sample(1.1, 0.);self.sample(1.1, 0.)
        failed = self.sample(.8, 0.)
        self.assertEqual(failed['phase'], 'fault')
        self.assertFalse(self.sample(.3)['body_ready'])
        with self.assertRaises(SensorError):self.act('attach', [4])
        self.assertEqual(self.relay.writes, before)
        self.assertEqual(self.relay.coils, [True]*4+[False]*4)

    def test_fresh_pressure_does_not_hide_stale_relay_readback_or_reader_failure(self):
        self.attached()
        self.clock.value += 1.3
        for reading in self.readings.values():
            reading.update(sample_at=self.clock.value)
        self.assertFalse(self.state()['body_ready'])
        self.engine.refresh()
        self.assertFalse(self.state()['body_ready'], 'same pressure cache reconfirmed after stale relay')
        self.sample(.1);self.sample(.3)
        self.assertTrue(self.state()['body_ready'])
        self.assertFalse(self.control.snapshot(self.readings, 'reader stopped')['body_ready'])

    def test_confirmed_release_pressure_changes_keep_permission_revision_and_outputs(self):
        self.attached();self.act('release', [4])
        for _ in range(4):self.sample(.3, overrides={4:dict(pressure_kpa=0.)})
        ready=self.state();revision=ready['state_revision'];writes=list(self.relay.writes)
        confirmed=ready['cups']['4']['first_qualified_at']
        self.assertTrue(ready['swing_ready'])
        self.assertFalse(ready['parameters']['release_hold_pressure_check_enabled'])
        for pressure in (-.6,-1.2,-1.5,-2.,-30.,2.1):
            with self.subTest(pressure=pressure):
                state=self.sample(.3,overrides={4:dict(pressure_kpa=pressure)})
                self.assertTrue(state['swing_ready'])
                self.assertEqual(state['state_revision'],revision)
                self.assertEqual(state['cups']['4']['pressure_kpa'],pressure)
                self.assertEqual(state['cups']['4']['first_qualified_at'],confirmed)
        self.assertEqual(self.relay.writes,writes)
        self.assertEqual(self.relay.coils,[False,True,True,True,True,False,False,False])

    def test_unconfirmed_or_new_release_still_requires_its_own_pressure_gate(self):
        self.attached();self.act('release',[4])
        for _ in range(5):
            self.assertFalse(self.sample(.3,overrides={4:dict(pressure_kpa=-1.2)})['swing_ready'])
        self.assertIsNone(self.state()['cups']['4']['first_qualified_at'])
        self.sample(.3,overrides={4:dict(pressure_kpa=0.)})
        self.assertTrue(self.sample(.3,overrides={4:dict(pressure_kpa=0.)})['swing_ready'])
        self.act('attach',[4]);self.sample(.1);self.sample(.3)
        self.assertTrue(self.state()['body_ready'])
        self.act('release',[4])
        for _ in range(5):
            self.assertFalse(self.sample(.3,overrides={4:dict(pressure_kpa=-1.2)})['swing_ready'])
        self.assertIsNone(self.state()['cups']['4']['first_qualified_at'])

    def test_release_hold_check_can_be_explicitly_enabled(self):
        data=dict(self.control.policy.values);data['release_hold_pressure_check_enabled']=True
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'policy.json';path.write_text(json.dumps(data),encoding='utf-8')
            self.control.policy=load_policy(path)
            self.attached();self.act('release',[4])
            for _ in range(4):self.sample(.3,overrides={4:dict(pressure_kpa=0.)})
            self.assertTrue(self.state()['swing_ready'])
            self.assertFalse(self.sample(.3,overrides={4:dict(pressure_kpa=-.6)})['swing_ready'])

    def test_vent_data_failure_still_revokes_and_cached_data_cannot_restore_permission(self):
        self.attached();self.act('release',[4])
        for _ in range(4):self.sample(.3,overrides={4:dict(pressure_kpa=0.)})
        self.assertTrue(self.sample(.3,overrides={4:dict(pressure_kpa=-1.2)})['swing_ready'])
        self.assertFalse(self.sample(.3,overrides={4:dict(pressure_kpa=-1.2,valid=False)})['swing_ready'])
        self.readings['4']['valid']=True
        self.assertFalse(self.state()['swing_ready'])
        self.assertFalse(self.sample(.3,overrides={4:dict(pressure_kpa=-1.2)})['swing_ready'])

    def test_positive_vent_pressure_qualifies_without_any_zero_sample(self):
        self.attached();self.act('release', [4])
        confirmed = self.clock.value
        self.assertTrue(self.state()['parameters']['release_positive_pressure_allowed'])
        for _ in range(3):
            self.assertFalse(self.sample(.3, overrides={4:dict(pressure_kpa=2.1)})['swing_ready'])
        ready = self.sample(.3, overrides={4:dict(pressure_kpa=2.1)})
        self.assertTrue(ready['swing_ready'])
        self.assertGreaterEqual(ready['cups']['4']['first_qualified_at']-confirmed,1.2-1e-8)
        self.assertEqual(self.relay.coils,[False,True,True,True,True,False,False,False])

    def test_positive_pressure_after_release_does_not_revoke_or_switch_outputs(self):
        self.attached();self.act('release', [4])
        for _ in range(4):self.sample(.3, overrides={4:dict(pressure_kpa=0.)})
        writes=list(self.relay.writes)
        for pressure in (2.1,2.2,1.8,0.7):
            self.assertTrue(self.sample(.3,overrides={4:dict(pressure_kpa=pressure)})['swing_ready'])
        self.assertEqual(self.relay.writes,writes)
        self.assertTrue(self.sample(.3,overrides={4:dict(pressure_kpa=-.6)})['swing_ready'])

    def test_positive_release_still_rejects_invalid_freshness_and_nonfinite_pressure(self):
        self.attached();self.act('release', [4])
        for changes in (dict(valid=False),dict(fresh=False),dict(pressure_kpa=float('nan')),
                        dict(pressure_kpa=102.)):
            with self.subTest(changes=changes):
                for _ in range(4):self.sample(.3,overrides={4:dict(pressure_kpa=2.1)})
                self.assertTrue(self.state()['swing_ready'])
                reading=dict(pressure_kpa=2.1);reading.update(changes)
                self.assertFalse(self.sample(.3,overrides={4:reading})['swing_ready'])

    def test_disabling_positive_release_uses_the_original_two_sided_range(self):
        data=dict(self.control.policy.values);data['release_positive_pressure_allowed']=False
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'policy.json';path.write_text(json.dumps(data),encoding='utf-8')
            self.control.policy=load_policy(path)
            self.attached();self.act('release',[4])
            for _ in range(4):self.assertFalse(self.sample(.3,overrides={4:dict(pressure_kpa=2.1)})['swing_ready'])
            self.sample(.3,overrides={4:dict(pressure_kpa=0.)})
            self.assertTrue(self.sample(.3,overrides={4:dict(pressure_kpa=0.)})['swing_ready'])

    def test_all_four_cups_release_at_positive_pressure_and_rebuild_attachment(self):
        self.attached()
        for sid in IDS:
            self.act('release',[sid])
            for _ in range(4):self.sample(.3,overrides={sid:dict(pressure_kpa=2.1)})
            self.assertTrue(self.state()['swing_ready'])
            self.act('attach',[sid]);self.sample(.1);self.sample(.3)
            self.assertTrue(self.state()['body_ready'])
        self.assertEqual(self.relay.coils,[True]*4+[False]*4)

    def test_late_qualification_cannot_beat_an_expired_deadline(self):
        self.act('prepare');self.sample(2.8)
        self.assertEqual(self.sample(.3)['phase'], 'fault')

    def test_lost_write_reply_faults_without_retry_or_global_cleanup(self):
        self.attached();self.relay.writes.clear();self.relay.fail_channel = 5
        with self.assertRaises(SensorError):self.act('release', [4])
        self.assertEqual(self.relay.writes, [(1,False),(5,True)])
        self.assertIsNone(self.engine.coils)
        self.engine.refresh()
        self.assertEqual(self.state()['phase'], 'fault')
        self.assertTrue(all(self.relay.coils[1:4]))

    def test_support_recheck_before_opening_valve_blocks_invalid_feedback(self):
        self.attached();self.relay.writes.clear()
        def loss(channel, enabled):
            if channel == 1 and not enabled:
                self.clock.value += .01
                self.readings['8'].update(sample_at=self.clock.value, valid=False)
        self.relay.after_write = loss
        with self.assertRaises(SensorError):self.act('release', [4])
        self.assertEqual(self.relay.writes, [(1,False)])
        self.assertFalse(self.relay.coils[4]);self.assertTrue(all(self.relay.coils[1:4]))

    def test_relay_mode_change_is_latched_and_not_repaired(self):
        self.attached();before = list(self.relay.writes)
        self.relay.coils[4] = True;self.engine.refresh()
        self.assertEqual(self.state()['phase'], 'fault')
        self.assertEqual(self.relay.writes, before)

    def test_stale_session_run_revision_and_duplicate_requests_never_write(self):
        for key, bad in (('stage_session','other'),('stage_run',99),('stage_state_revision',999),('stage_policy_sha256','old')):
            request = self.request('prepare');request[key] = bad
            with self.assertRaises(SensorError):self.control.command(request, lambda:self.readings)
            self.assertEqual(self.relay.writes, [])
        request = self.request('prepare');self.control.command(request, lambda:self.readings)
        before = list(self.relay.writes)
        with self.assertRaises(SensorError):self.control.command(request, lambda:self.readings)
        self.assertEqual(self.relay.writes, before)

    def test_invalid_feedback_retires_cached_permission_before_a_release(self):
        self.attached();request = self.request('release', [4]);before = list(self.relay.writes)
        self.clock.value += .1
        self.readings['8'].update(sample_at=self.clock.value, valid=False)
        with self.assertRaises(SensorError):self.control.command(request, lambda:self.readings)
        self.assertEqual(self.relay.writes, before)

    def test_manual_takeover_cancels_stage_permissions_but_preserves_manual_semantics(self):
        self.attached();request = self.request('release', [4])
        self.control.invalidate('manual pump/vent takeover')
        self.engine.execute('vent', [12])
        self.assertFalse(self.state()['active']);self.assertFalse(self.state()['body_ready'])
        self.assertEqual(self.relay.coils, [True,True,False,True,False,False,True,False])
        before = list(self.relay.writes)
        with self.assertRaises(SensorError):self.control.command(request, lambda:self.readings)
        self.assertEqual(self.relay.writes, before)

    def test_restart_never_adopts_old_ready_or_old_permissions(self):
        self.attached();request = self.request('release', [4]);before = list(self.relay.writes)
        other = SuctionStageController(self.engine, load_policy(), self.clock.now, 'new-service')
        self.assertFalse(other.snapshot(self.readings)['body_ready'])
        with self.assertRaises(SensorError):other.command(request, lambda:self.readings)
        self.assertEqual(self.relay.writes, before)

    def test_confirmation_time_is_not_reported_as_a_new_zero_to_vacuum_measurement(self):
        self.relay.coils = [True]*4+[False]*4;self.engine.refresh();self.sample(0)
        self.act('prepare');self.sample(.1);result = self.sample(.3)
        self.assertEqual(result['cups']['4']['initial_pressure_kpa'], -25.)
        self.assertFalse(result['cups']['4']['output_changed'])
        self.assertAlmostEqual(result['cups']['4']['confirmed_to_threshold_s'], .1)
        self.assertAlmostEqual(result['cups']['4']['confirmed_to_ready_s'], .4)
        self.assertFalse(result['cups']['4']['prediction_is_permission'])
        self.assertEqual(result['cups']['4']['timing_basis'], 'final_output_readback_to_qualifying_pressure_sample')


class PolicyValidation(unittest.TestCase):
    def test_nonfinite_boolean_positive_threshold_and_unknown_keys_are_rejected(self):
        original = json.loads(POLICY_PATH.read_text(encoding='utf-8'))
        for key, value in (('attach_threshold_kpa',20),('attach_timeout_seconds',float('nan')),
                           ('release_min_seconds',True),('minimum_samples',1),
                           ('attach_hold_pressure_check_enabled',0),('release_positive_pressure_allowed',0),
                           ('release_hold_pressure_check_enabled',0),('unknown',1)):
            data = dict(original);data[key] = value
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder)/'policy.json';path.write_text(json.dumps(data),encoding='utf-8')
                with self.assertRaises(SensorError):load_policy(path)


if __name__ == '__main__':unittest.main()
