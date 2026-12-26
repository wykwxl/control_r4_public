"""Direction changes while a single offline planning job is outstanding."""
from concurrent.futures import Future
import io
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import time
from unittest import TestCase
from unittest.mock import Mock, patch

from coordination import stick


class IntentTests(TestCase):
    def setUp(self):
        finite = patch.object(stick, 'finite')
        self.hw = finite.start()
        self.addCleanup(finite.stop)
        self.s = stick.Session('v4-30-standard', dict(stage_session='s', stage_run=1),
                               Mock(), Mock(), False)
        self.s.inspect = Mock(return_value=dict(state='STICK_IDLE', stage_gate=1))
        self.s.executor.submit.side_effect = lambda fn, history, key, *, withdraw=None: Future()
        self.s.planner.publish.return_value = 'new'
        self.s.phase, self.s.gate, self.s.centered = 'hold', 1, True
        self.s.ticket, self.s.challenge = 's 1', 'initial'

    def pulse(self, direction):
        return self.s.handle(dict(owner=self.s.owner, seq=self.s.seq+1,
                                  challenge=self.s.challenge, direction=direction),
                             neutral=direction=='-')

    def complete(self):
        self.s.future.set_result(('FL', time.monotonic()))

    def private(self):
        self.hw.motor._call.assert_not_called()
        self.s.planner.publish.assert_not_called()
        self.assertFalse(self.s.token)

    def test_direct_center_then_resume_requires_fresh_ready_sample(self):
        self.pulse('w')
        self.complete()
        self.assertEqual(self.pulse('-')['phase'], 'hold')
        self.pulse('-')
        self.private()
        self.pulse('w')
        self.private()
        self.assertEqual(self.pulse('w')['phase'], 'checking')
        self.s.executor.submit.assert_called_once()
        self.s.planner.publish.assert_called_once_with('', 'w')
        self.s.inspect.return_value.update(state='STICK_READY', stick_ready=True)
        self.assertEqual(self.pulse('w')['phase'], 'ready')
        self.pulse('-')
        self.hw.motor._call.assert_called_once_with('stick-load s 1 1 new w')
        self.assertEqual(self.pulse('w')['phase'], 'moving')
        self.assertEqual(self.hw.motor._call.call_count, 2)

    def test_center_during_redirect_never_publishes_old_direction(self):
        self.s.profile = 'pair-v3'
        self.pulse('w')
        self.complete()
        self.pulse('s')
        self.assertEqual(self.s.source, 'redirect')
        self.complete()
        self.pulse('-')
        self.private()
        self.pulse('a')
        self.pulse('a')
        self.private()
        self.complete()
        self.pulse('a')
        self.s.planner.publish.assert_called_once_with('', 'a')
        self.hw.motor._call.assert_called_once_with('stick-load s 1 1 new a')

    def miss(self):
        self.s.committed = 'w'
        self.s.gate = self.s.inspect.return_value['stage_gate'] = 2
        self.s.preview = ('w', 's', time.monotonic(), Future())
        self.pulse('a')
        self.assertEqual(self.s.source, 'miss')
        self.complete()

    def test_return_to_prediction_keeps_one_export(self):
        self.miss()
        self.assertEqual(self.pulse('s')['direction'], 's')
        self.private()
        self.pulse('s')
        self.s.executor.submit.assert_not_called()
        self.s.planner.publish.assert_called_once_with('w', 's')
        self.hw.motor._call.assert_called_once_with('stick-load s 1 2 new s')

    def test_miss_then_center_preserves_actual_export_identity(self):
        self.miss()
        self.pulse('-')
        self.private()
        self.assertEqual(self.s.preview[:2], ('w', 's'))
        self.pulse('a')
        self.pulse('a')
        self.private()
        self.s.executor.submit.assert_called_once_with(self.s.compute, 'w', 'a')

    def test_changed_gate_cannot_load_cached_step(self):
        self.pulse('d')
        self.complete()
        self.pulse('-')
        self.s.inspect.return_value.update(stage_gate=2)
        with self.assertRaisesRegex(RuntimeError, '停稳边界变化'):
            self.pulse('d')
        self.private()

    def test_centered_startup_still_loads_initial_posture(self):
        self.s.gate = self.s.inspect.return_value['stage_gate'] = 0
        self.s.plan('-')
        self.complete()
        self.assertEqual(self.pulse('-')['phase'], 'checking')
        self.hw.motor._call.assert_called_once_with('stick-load s 1 0 new -')

    def forward_preview(self):
        self.s.phase, self.s.key = 'moving', 'w'
        self.s.inspect.return_value.update(state='STICK_MOVE')
        self.pulse('w')
        self.pulse('w')
        if self.s.profile.startswith('v4-'):
            self.s.executor.submit.assert_called_once_with(self.s.compute, 'w', 'w',
                                                          withdraw=self.s.withdraw)
            self.assertFalse(self.s.withdraw.is_set())
        else:
            self.s.executor.submit.assert_called_once_with(self.s.compute, 'w', 'w')
        return self.s.preview[3]

    def test_reverse_preview_waits_for_success_then_landing_and_new_sample(self):
        first = self.forward_preview()
        self.pulse('s')
        self.pulse('s')
        self.s.executor.submit.assert_called_once()
        first.set_result(('RR', time.monotonic()))
        self.pulse('s')
        self.s.executor.submit.assert_called_with(self.s.compute, 'w', 's')
        self.s.preview[3].set_result(('RR', time.monotonic()))
        self.s.inspect.return_value.update(state='STICK_SETTLE')
        self.pulse('s')
        self.private()
        self.assertEqual((self.s.key, self.s.committed), ('w', ''))
        self.s.inspect.return_value.update(state='STICK_IDLE', stage_gate=2)
        self.pulse('s')
        self.pulse('-')
        self.private()
        self.assertEqual((self.s.phase, self.s.committed), ('hold', 'w'))
        self.pulse('s')
        self.pulse('s')
        self.assertEqual(self.s.executor.submit.call_count, 2)
        self.hw.motor._call.assert_called_once_with('stick-load s 1 2 new s')

    def test_one_replacement_per_swing_and_latest_request_wins(self):
        self.s.profile = 'pair-v3'
        self.forward_preview().set_result(('B', time.monotonic()))
        for k in ('s','-','s','a','w','s'):
            self.pulse(k)
        self.s.executor.submit.assert_called_once()
        self.pulse('s')
        self.s.preview[3].set_result(('A', time.monotonic()))
        self.pulse('d')
        self.pulse('d')
        self.assertEqual(self.s.executor.submit.call_count, 2)
        self.s.inspect.return_value.update(state='STICK_IDLE', stage_gate=2)
        self.pulse('s')
        self.pulse('d')
        self.pulse('d')
        self.private()
        self.s.executor.submit.assert_called_with(self.s.compute, 'w', 'd')
        self.complete()
        self.pulse('d')
        self.hw.motor._call.assert_called_once_with('stick-load s 1 2 new d')

    def test_rejection_cannot_be_replaced_by_new_hint(self):
        first = self.forward_preview()
        self.pulse('s')
        first.set_exception(stick.CandidateRejected('support'))
        self.pulse('s')
        self.pulse('s')
        self.assertEqual((self.s.phase, self.s.pause), ('moving', 'candidate'))
        self.s.executor.submit.assert_called_once()
        self.private()

    def test_unknown_error_on_replacement_is_not_swallowed(self):
        self.forward_preview().set_result(('RR', time.monotonic()))
        self.pulse('s')
        self.pulse('s')
        self.assertEqual(self.s.preview[1], 's')
        self.s.preview[3].set_exception(RuntimeError('planner exited'))
        with self.assertRaisesRegex(RuntimeError, 'planner exited'):
            self.pulse('d')
        self.private()

    def test_only_two_reverse_hints_can_withdraw_forward(self):
        first = self.forward_preview()
        for key in ('s','-','a','a','d','d','s'):
            self.pulse(key)
        self.assertFalse(self.s.withdraw.is_set())
        self.pulse('s')
        self.assertTrue(self.s.withdraw.is_set())
        self.s.executor.submit.assert_called_once()
        first.set_exception(stick.PreviewWithdrawn('ok'))
        self.pulse('s')
        self.s.executor.submit.assert_called_with(self.s.compute, 'w', 's')
        self.assertEqual((self.s.phase,self.s.key,self.s.committed), ('moving','w',''))
        self.assertIsNone(self.s.withdraw)
        self.private()

    def test_landing_during_withdrawal_waits_for_ack_and_live_intent(self):
        first = self.forward_preview()
        self.pulse('s')
        self.pulse('s')
        self.s.inspect.return_value.update(state='STICK_IDLE',stage_gate=2)
        self.pulse('s')
        self.pulse('s')
        self.assertEqual(self.s.phase,'hold')
        first.set_exception(stick.PreviewWithdrawn('ok'))
        self.pulse('-')
        self.s.executor.submit.assert_called_once()
        self.pulse('d')
        self.s.executor.submit.assert_called_with(self.s.compute,'w','d')
        self.private()

    def test_unrequested_withdrawal_is_terminal(self):
        self.forward_preview().set_exception(stick.PreviewWithdrawn('unexpected'))
        with self.assertRaisesRegex(RuntimeError, '撤销状态不符'):
            self.pulse('w')
        self.private()

    def test_withdrawal_protocol_binds_gate_frame_and_direction(self):
        with TemporaryDirectory() as tmp:
            p = stick.Planner(Path(tmp), 'v4-30-optimized')
            p.history, p.checkpoint, p.process = 'w', True, Mock()
            event = Event()
            event.set()
            for ack in ('@withdrawn 3 w 8 w','@withdrawn 2 w 16 w',
                        '@withdrawn 2 s 8 w','@export 2 w','@poll 2 w 16'):
                p.process.stdin = io.StringIO()
                p.process.stdout = io.StringIO('@swing RR\n@poll 2 w 8\n'+ack+'\n')
                with self.assertRaisesRegex(RuntimeError, '撤销回执不符'):
                    p.prepare('w','w',withdraw=event)
            p.process.stdin = io.StringIO()
            p.process.stdout = io.StringIO('@swing RR\n@poll 2 w 8\n@withdrawn 2 w 8 w\n')
            with self.assertRaises(stick.PreviewWithdrawn):
                p.prepare('w','w',withdraw=event)
            self.assertEqual(p.process.stdin.getvalue(),'preview 2 w\nwithdraw 2 w 8\n')
            self.assertEqual(p.history,'w')
            event.clear()
            p.process.stdin = io.StringIO()
            p.process.stdout = io.StringIO('@swing RR\n@poll 2 w 8\n@export 2 w\n')
            self.assertEqual(p.prepare('w','w',withdraw=event),'RR')
            self.assertEqual(p.process.stdin.getvalue(),'preview 2 w\nkeep 2 w 8\n')
            self.assertEqual(p.history,'ww')
