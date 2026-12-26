# 功能与用途：自动化回归：检查吸盘的双足吸盘分组事务、部分失败及许可隔离，用于板端或隔离测试环境中的功能验证。
"""Board-only pair transactions with memory relays; never opens a UART."""
import unittest

from test_stage_control import Clock, Relay
from suction_app.biped_stage_control import BipedSuctionStageController, GROUPS, select_stage
from suction_app.manual_config import IDS, TEMPLATE, load_settings
from suction_app.manual_engine import ManualEngine
from suction_app.protocol import SensorError
from suction_app.stage_control import SuctionStageController, load_policy


class TimedRelay(Relay):
    def __init__(self, clock):
        super().__init__()
        self.clock = clock

    def set_channel(self, channel, enabled):
        super().set_channel(channel, enabled)
        self.clock.value += .01


class BipedGas(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.relay = TimedRelay(self.clock)
        self.engine = ManualEngine(self.relay, load_settings(TEMPLATE), self.clock.now)
        self.engine.refresh()
        self.control = BipedSuctionStageController(self.engine, load_policy(), self.clock.now, 'pair-service')
        self.readings = {}
        self.counter = 0
        self.sample(0)

    def sample(self, delta, overrides=None):
        self.clock.value += delta
        self.readings = {str(sid): dict(valid=True, fresh=True, sample_at=self.clock.value,
                                       pressure_kpa=-30. if self.relay.coils[slot] else 0.) for slot, sid in enumerate(IDS)}
        for sid, fields in (overrides or {}).items():
            self.readings[str(sid)].update(fields)
        self.engine.refresh()
        return self.control.snapshot(self.readings)

    def request(self, command, group=None):
        state = self.control.snapshot(self.readings)
        self.counter += 1
        return dict(stage_command=command, group=group,
                    ids=list(IDS) if command == 'prepare' else list(GROUPS[group]) if group else [],
                    request_id='pair-'+str(self.counter), stage_session=state['session'], stage_run=state['run'],
                    stage_state_revision=state['state_revision'], stage_policy_sha256=state['policy_sha256'])

    def act(self, command, group=None):
        return self.control.command(self.request(command, group), lambda: self.readings)

    def attached(self):
        self.act('prepare')
        self.sample(.1)
        self.assertTrue(self.sample(.3)['body_ready'])

    def released(self):
        self.attached()
        result = self.act('release', 'A')
        self.sample(.3)
        self.assertFalse(self.sample(.3)['swing_ready'])
        self.assertTrue(self.sample(.7)['swing_ready'])
        return result

    def test_two_cups_have_distinct_output_times_and_both_must_confirm(self):
        result = self.released()
        self.assertLess(result['cup_outputs_confirmed_at']['4'], result['cup_outputs_confirmed_at']['8'])
        state = self.control.snapshot(self.readings)
        self.assertEqual(state['release_ids'], [4, 8])
        self.assertEqual(state['support_ids'], [12, 16])
        self.assertFalse(state['physical_contact_measured'])
        self.assertTrue(all(state['cups'][str(sid)]['ready'] for sid in IDS))

    def test_second_cup_missing_threshold_faults_without_retry(self):
        self.attached()
        self.act('release', 'A')
        before = list(self.relay.writes)
        for _ in range(12):
            state = self.sample(.3, {8: dict(pressure_kpa=-5.)})
        self.assertTrue(state['fault'])
        self.assertFalse(state['swing_ready'])
        self.assertEqual(self.relay.writes, before)

    def test_support_is_rechecked_before_second_cup_write(self):
        self.attached()
        def disturb(channel, enabled):
            if channel == 5 and enabled:
                self.readings['12']['valid'] = False
        self.relay.after_write = disturb
        with self.assertRaises(SensorError):
            self.act('release', 'A')
        self.assertNotIn((6, True), self.relay.writes)
        self.assertEqual(self.control.last_transaction['confirmed_ids'], [4])
        self.assertTrue(self.control.fault)

    def test_lost_second_valve_ack_records_partial_result_and_never_replays(self):
        self.attached()
        self.relay.fail_channel = 6
        request = self.request('release', 'A')
        with self.assertRaises(SensorError):
            self.control.command(request, lambda: self.readings)
        self.assertTrue(self.relay.coils[5])  # The physical write happened before its ACK was lost.
        self.assertEqual(self.control.last_transaction['confirmed_ids'], [4])
        self.assertTrue(self.control.last_transaction['outputs_known'])
        before = list(self.relay.writes)
        with self.assertRaises(SensorError):
            self.control.command(request, lambda: self.readings)
        self.assertEqual(self.relay.writes, before)
        self.act('cancel')
        self.assertIsNone(self.control.fault)
        self.assertTrue(self.control.last_fault)
        self.assertEqual(self.relay.writes, before)

    def test_pressure_elasticity_retains_confirmed_permits_and_stale_data_does_not(self):
        self.released()
        retained = self.sample(.3, {4: dict(pressure_kpa=-4.), 8: dict(pressure_kpa=-5.), 12: dict(pressure_kpa=-1.)})
        self.assertTrue(retained['swing_ready'])
        lost = self.sample(.3, {12: dict(valid=False)})
        self.assertFalse(lost['supports_ready'])
        self.assertFalse(lost['swing_ready'])

    def test_single_and_pair_modes_cannot_take_over_each_other(self):
        single = SuctionStageController(self.engine, load_policy(), self.clock.now)
        single.active = True
        before = list(self.relay.writes)
        with self.assertRaises(SensorError):
            select_stage('suction_biped_stage', dict(stage_command='prepare'), single, self.control)
        self.assertEqual(self.relay.writes, before)
        single.active = False
        self.attached()
        before = list(self.relay.writes)
        with self.assertRaises(SensorError):
            select_stage('suction_stage', dict(stage_command='prepare'), single, self.control)
        self.assertEqual(self.relay.writes, before)
        single.active = True
        single.cups = dict(self.control.cups)
        single_request = dict(request_id='single-request', stage_session=single.session, stage_run=0,
                              stage_state_revision=single.snapshot(self.readings)['state_revision'],
                              stage_policy_sha256=single.policy.sha256, stage_command='release', ids=[4, 8])
        with self.assertRaises(SensorError):
            single.command(single_request, lambda: self.readings)
        self.assertEqual(self.relay.writes, before)

    def test_cross_pair_ids_and_expired_tokens_never_write(self):
        self.attached()
        before = list(self.relay.writes)
        request = self.request('release', 'A')
        request['ids'] = [4, 12]
        with self.assertRaises(SensorError):
            self.control.command(request, lambda: self.readings)
        request = self.request('release', 'A')
        request['stage_state_revision'] -= 1
        with self.assertRaises(SensorError):
            self.control.command(request, lambda: self.readings)
        self.assertEqual(self.relay.writes, before)


if __name__ == '__main__':
    unittest.main()
