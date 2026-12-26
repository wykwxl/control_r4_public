# 功能与用途：自动化回归：检查联合控制的四杯准备、有限推身试验和末态保持，用于板端或隔离测试环境中的功能验证。
"""Board-only checks for the finite four-cup body trial and its terminal hold."""
import contextlib
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import uuid

from fixture import Rig, board
from coordination import job
from coordination.sequence import BODY_TEST_HOLD_S, Interlock, OneLeg


class FinalPorts:
    def __init__(self, rig):
        self.rig, self.policy = rig, rig.policy

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def motor_status(self):
        return self.rig.motor_status()

    def motor_action(self, command):
        return self.rig.motor_action(command)

    def gas_status(self):
        return self.rig.gas_status()

    def gas_action(self, *args):
        return self.rig.gas_action(*args)


class CombinedBodyTrial(unittest.TestCase):
    def setUp(self):
        self.rig = Rig()
        self.anchor = self.rig.anchor()

    def controller(self):
        r = self.rig
        return OneLeg(r, r.plan, self.anchor, r.policy.values, r.observe, lambda: None,
                      clock=r.clock, sleep=r.sleep, body_only=True)

    def test_exactly_one_body_continue_and_no_release_or_swing(self):
        r = self.rig
        observed = []
        control = self.controller()

        def observe(phase, m, g, action):
            r.observe(phase, m, g, action)
            if phase == 'BODY_OBSERVE' and m['stage_ready']:
                observed.append(r.clock())

        control.observe = observe
        control.run()
        self.assertEqual(r.motion, ['stage-start 1 '+r.plan.path, 'stage-next fixture-motor 5 1'])
        self.assertEqual(r.air, [('prepare', [4,8,12,16])])
        self.assertEqual(r.m['stage_gate'], 2)
        self.assertEqual(r.m['completed_steps'], 0)
        self.assertEqual(r.phases[-1], 'BODY_TEST_DONE')
        self.assertGreaterEqual(observed[-1]-observed[0], BODY_TEST_HOLD_S)
        self.assertEqual(r.relay.coils, [True]*4+[False]*4)
        with self.assertRaises(Interlock):
            control.advance(2, r.motor_status(), r.gas_status())
        for command in ('release', 'attach'):
            with self.subTest(command=command), self.assertRaises(Interlock):
                control.gas_action(command, [4], r.gas_status())
        self.assertEqual(len(r.motion), 2)
        self.assertEqual(len(r.air), 1)

    def test_load_pressure_during_positioning_reaches_automatic_pumping(self):
        r = self.rig
        r.pressure_override[16] = .6
        r.sample()
        pumping_boundary = []

        def load_pressure():
            if r.relay.coils[3]:
                r.pressure_override.pop(16, None)
            elif r.m['state'] == 'BRIDGE':
                r.pressure_override[16] = -.6 if r.t % .6 < .3 else .6

        def observe(phase, m, g, action):
            r.observe(phase, m, g, action)
            if phase == 'SEND_PREPARE':
                pumping_boundary.append((m['state'], m['stage_gate'], m['stage_ready']))

        r.injection = load_pressure
        control = self.controller()
        control.observe = observe
        control.run()
        self.assertEqual(pumping_boundary, [('STAGE_WAIT', 1, True)])
        self.assertEqual(r.air, [('prepare', [4,8,12,16])])
        self.assertEqual(len(r.motion), 2)
        self.assertEqual(r.phases[-1], 'BODY_TEST_DONE')

    def test_pressure_excursion_during_final_observation_does_not_cancel_confirmed_pumping(self):
        r = self.rig

        def lose_pressure():
            if r.phases and r.phases[-1] == 'BODY_OBSERVE':
                r.pressure_override[8] = -5.

        r.injection = lose_pressure
        self.controller().run()
        self.assertEqual(r.phases[-1], 'BODY_TEST_DONE')
        self.assertEqual(r.air, [('prepare', [4,8,12,16])])

    def test_invalid_pressure_during_final_observation_still_prevents_success(self):
        r = self.rig
        def invalid_pressure():
            if r.phases and r.phases[-1] == 'BODY_OBSERVE':
                r.pressure_override[8] = float('nan')
        r.injection = invalid_pressure
        with self.assertRaisesRegex(Interlock, 'ID8'):
            self.controller().run()
        self.assertNotIn('BODY_TEST_DONE', r.phases)
        self.assertEqual(r.air, [('prepare', [4,8,12,16])])

    def test_recovered_permission_revision_is_still_rejected_in_body_hold(self):
        r = self.rig
        changed = []

        def new_revision():
            if r.phases and r.phases[-1] == 'BODY_OBSERVE' and not changed:
                r.stage.revision += 1
                changed.append(True)

        r.injection = new_revision
        with self.assertRaisesRegex(Interlock, '许可曾变化'):
            self.controller().run()
        self.assertNotIn('BODY_TEST_DONE', r.phases)

    def test_final_hold_cancels_both_permits_without_relay_writes(self):
        r = self.rig
        control = self.controller()
        control.run()
        r.pressure_override[16] = -19.9
        r.sleep(.3)
        writes = list(r.relay.writes)
        factory = lambda: FinalPorts(r)
        self.assertTrue(board.freeze_owned_motor(self.anchor, factory)[0])
        self.assertTrue(board.retire_suction(self.anchor, list(set(control.cup_requests.values())), factory)[0])
        with patch.object(board.time, 'monotonic', r.clock):
            m, g = board.check_body_hold(self.anchor, factory)
        self.assertEqual(m['state'], 'CURRENT_HOLD')
        self.assertTrue(m['stage_cancelled'])
        self.assertFalse(g['stage']['active'])
        self.assertEqual(g['coils'], [True]*4+[False]*4)
        self.assertEqual(g['pressures']['16']['pressure_kpa'], -19.9)
        self.assertEqual(r.relay.writes, writes)
        self.assertEqual(r.motion[-1], 'hold')

    def test_terminal_cleanup_uncertainty_is_fault_not_trial_complete(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            for hold_ok, cancel_ok in ((False, True), (True, False)):
                state = dict(job=uuid.uuid4().hex, phase='BODY_TEST_DONE', active=True,
                             motor_requested=True, suction_requests=['owned'], log=str(directory/'log.jsonl'))
                journal = job.Journal(directory, state)
                with patch.object(job, 'freeze_owned_motor', return_value=(hold_ok, 'hold')), \
                     patch.object(job, 'retire_suction', return_value=(cancel_ok, 'cancel')), \
                     patch.object(job, 'check_body_hold') as checked:
                    journal.terminal('BODY_TEST_COMPLETE', 'done', self.anchor, cleanup=True, body_test=True)
                self.assertEqual(journal.state['phase'], 'FAULT')
                self.assertFalse(journal.state['active'])
                self.assertFalse(journal.state['body_end_checked'])
                checked.assert_not_called()

    def test_terminal_live_feedback_failure_is_fault_not_trial_complete(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            journal = job.Journal(directory, dict(job=uuid.uuid4().hex, active=True, motor_requested=True,
                                                  suction_requests=['owned'], log=str(directory/'log.jsonl')))
            with patch.object(job, 'freeze_owned_motor', return_value=(True, 'hold')), \
                 patch.object(job, 'retire_suction', return_value=(True, 'cancel')), \
                 patch.object(job, 'check_body_hold', side_effect=Interlock('pressure invalid')):
                journal.terminal('BODY_TEST_COMPLETE', 'done', self.anchor, cleanup=True, body_test=True)
            self.assertEqual(journal.state['phase'], 'FAULT')
            self.assertIn('pressure invalid', journal.state['reason'])

    def test_legacy_trials_are_rejected_by_the_combined_cli(self):
        from coordination.cli import main
        for args in (['body-test'], ['start'], ['prepare-left-rear'], ['check', '--left-rear'],
                     ['check', '--steps', '1'], ['manual-start', '--steps', '1', '--lift70', '--supported-test']):
            with self.subTest(args=args), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                main(args)
        with self.assertRaises(Interlock):
            job._start(30, body_only=True)
        with self.assertRaises(Interlock):
            job.start(manual=True, steps=1, supported_test=True)
