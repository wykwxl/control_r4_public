"""No live sockets, no motor process."""
from concurrent.futures import Future
from coordination.sequence import Interlock
import io
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock, patch
from coordination import stick


class SessionTests(TestCase):
    def setUp(self):
        self.s=stick.Session('pair-v3',dict(stage_session='s',stage_run=1),Mock(),Mock(),False)
        self.s.phase='ready'
        self.s.gate=1
        self.s.key='w'
        self.s.challenge='once'
        self.s.ticket='s 1'
        self.s.centered=True
        self.s.received=stick.time.monotonic()
        self.s.deadline=self.s.received+stick.LEASE
        self.s.inspect=Mock(return_value=dict(state='STICK_READY',stick_ready=True,stage_gate=1))
        self.s.executor.submit.return_value=Future()
        mock=patch.object(stick,'finite')
        self.hw=mock.start()
        self.addCleanup(mock.stop)

    def send(self, **change):
        data=dict(owner=self.s.owner,seq=self.s.seq+1,challenge=self.s.challenge,direction='w')
        self.s.handle({**data,**change})

    def test_old_samples(self):
        for item in [dict(owner='wrong'),dict(seq=2),dict(seq=True),dict(challenge='old'),
                     dict(direction='ww'),dict(trajectory='/tmp/file')]:
            with self.assertRaises(RuntimeError):
                self.send(**item)
        self.s.deadline=0
        with self.assertRaises(RuntimeError):
            self.send()
        self.hw.motor._call.assert_not_called()

    def test_center_and_replan(self):
        self.send(direction='-')
        self.assertEqual(self.s.phase,'ready')
        self.send(direction='s')
        self.assertEqual(self.s.phase,'planning')
        self.hw.motor._call.assert_not_called()

    def test_interlocks(self):
        self.hw.check_outputs.side_effect=RuntimeError('gas')
        with self.assertRaisesRegex(RuntimeError,'gas'):
            self.send()
        self.hw.motor._call.assert_not_called()

    def test_late_reply(self):
        self.s.received-=.5
        with self.assertRaises(RuntimeError):
            self.send()
        self.hw.motor._call.assert_not_called()

    def test_no_second_step_even_on_held_input_until_landing(self):
        self.send()
        self.s.inspect.return_value=dict(state='STICK_SETTLE',stage_gate=1)
        self.send()
        self.s.inspect.return_value=dict(state='STICK_IDLE',stage_gate=2)
        self.send()
        self.assertEqual(self.s.phase,'hold')
        self.send()
        self.assertEqual(self.s.phase,'planning')
        self.hw.motor._call.assert_called_once()

    def test_close_is_terminal(self):
        self.s.close()
        with self.assertRaises(RuntimeError):
            self.send()
        self.hw.motor._call.assert_called_once_with('stick-close s 1')

    def begin_swing(self):
        self.send()
        self.hw.motor._call.reset_mock()
        self.s.inspect.return_value=dict(state='STICK_MOVE',stage_gate=1)
        self.send(direction='s')
        self.s.executor.submit.assert_not_called()
        self.send(direction='s')
        self.s.executor.submit.assert_called_once_with(self.s.compute,'w','s')
        self.assertEqual((self.s.phase,self.s.key,self.s.committed),('moving','w',''))
        return self.s.executor.submit.return_value

    def land(self):
        self.s.inspect.return_value=dict(state='STICK_IDLE',stage_gate=2)
        self.send(direction='s')
        self.assertEqual((self.s.phase,self.s.committed),('hold','w'))
        self.hw.motor._call.assert_not_called()
        self.s.planner.publish.assert_not_called()

    def test_prediction_is_not_permission(self):
        job=self.begin_swing()
        job.set_result(('RR',stick.time.monotonic()))
        self.send(direction='a')
        self.land()
        for _ in range(3):
            self.send(direction='-')
        self.send(direction='s')
        self.send(direction='-')
        self.hw.motor._call.assert_not_called()
        self.s.planner.publish.assert_not_called()
        self.s.planner.publish.return_value='new'
        self.send(direction='s')
        self.send(direction='s')
        self.s.planner.publish.assert_called_once_with('w','s')
        self.hw.motor._call.assert_called_once_with('stick-load s 1 2 new s')
        self.s.inspect.return_value=dict(state='STICK_READY',stick_ready=True,stage_gate=2)
        self.send(direction='s')
        self.send(direction='-')
        self.hw.motor._call.assert_called_once()
        self.send(direction='s')
        self.assertTrue(self.hw.motor._call.call_args.args[0].startswith('stick-go s 1 2 new '))
        self.s.executor.submit.assert_called_once()

    def test_late_redirect_never_loads_wrong_direction(self):
        job=self.begin_swing()
        self.land()
        self.send(direction='d')
        self.send(direction='w')
        self.s.executor.submit.assert_called_once()
        job.set_result(('RR',stick.time.monotonic()))
        replacement=Future()
        self.s.executor.submit.return_value=replacement
        self.send(direction='a')
        self.s.executor.submit.assert_called_with(self.s.compute,'w','a')
        self.hw.motor._call.assert_not_called()
        self.s.planner.publish.assert_not_called()
        replacement.set_result(('FL',stick.time.monotonic()))
        self.send(direction='a')
        self.s.planner.publish.assert_called_once_with('w','a')

    def test_bad_gate_prevents_prediction(self):
        self.send()
        self.s.inspect.return_value=dict(state='STICK_MOVE',stage_gate=2)
        with self.assertRaises(RuntimeError):
            self.send()
        self.s.executor.submit.assert_not_called()

    def test_disconnect_drops_preview(self):
        job=self.begin_swing()
        self.s.close()
        job.set_result(('RR',stick.time.monotonic()))
        with self.assertRaises(RuntimeError):
            self.send(direction='s')
        self.s.planner.publish.assert_not_called()
        self.hw.motor._call.assert_called_once_with('stick-close s 1')

    def test_failed_preview_does_not_retry(self):
        job=self.begin_swing()
        job.set_exception(RuntimeError('model gate'))
        with self.assertRaisesRegex(RuntimeError,'model gate'):
            self.send(direction='s')
        self.s.executor.submit.assert_called_once()
        self.hw.motor._call.assert_not_called()

    def single(self):
        self.s.profile='v4-30-standard'
        self.s.token='token'

    def test_rejected_preview_waits_for_landing_and_new_center(self):
        self.single()
        job=self.begin_swing()
        job.set_exception(stick.CandidateRejected('support'))
        for _ in range(3):
            self.send(direction='a')
        self.assertEqual(self.s.phase,'moving')
        self.land()
        for _ in range(2):
            self.send(direction='s')
        self.s.executor.submit.assert_called_once()
        self.assertFalse(self.s.centered)
        self.s.advance('-',self.s.inspect(),False)
        self.assertFalse(self.s.centered)
        self.s.advance('-',self.s.inspect(),True)
        self.send(direction='a')
        self.s.executor.submit.assert_called_with(self.s.compute,'w','a')
        self.hw.motor._call.assert_not_called()

    def test_rejected_plan_never_published(self):
        self.single()
        self.s.phase='hold'
        self.s.inspect.return_value=dict(state='STICK_IDLE',stage_gate=1)
        self.send()
        self.s.future.set_exception(stick.CandidateRejected('touchdown'))
        self.send()
        self.assertEqual((self.s.phase,self.s.centered,self.s.committed),('hold',False,''))
        self.s.planner.publish.assert_not_called()
        self.hw.motor._call.assert_not_called()

    def test_reject_must_match_snapshot(self):
        with TemporaryDirectory() as tmp:
            p=stick.Planner(Path(tmp),'v4-30-standard')
            p.process=Mock()
            p.checkpoint=True
            p.history='ws'
            for ack in ['4 a s support .02 .001','3 a w support .02 .001',
                        '3 a s other .02 .001','3 a s support nan .001']:
                p.process.stdout=io.StringIO('@swing FL\n@rejected '+ack+'\n')
                with self.assertRaises(Interlock):
                    p.prepare('ws','a')
            p.process.stdout=io.StringIO('@swing FL\n@rejected 3 a s support -.02 .001\n')
            with self.assertRaises(stick.CandidateRejected):
                p.prepare('ws','a')
            self.assertEqual(p.history,'ws')
            p.process.stdout=io.StringIO('@swing RR\n@export 3 s\n')
            self.assertEqual(p.prepare('ws','s'),'RR')
            self.assertEqual(p.history,'wss')

    def test_speed_reset_disarms_after_settling(self):
        self.single()
        self.s.inspect.return_value.update(stick_ready=False,stick_speed_pending=True)
        self.send()
        self.send()
        self.hw.motor._call.assert_not_called()
        self.s.inspect.return_value.update(stick_ready=True,stick_speed_pending=False)
        self.hw.motor._call.return_value='OK unloaded'
        self.send()
        self.s.inspect.return_value=dict(state='STICK_IDLE',stage_gate=1)
        self.send()
        self.hw.motor._call.assert_called_once_with('stick-drop s 1 1 token')
        self.assertEqual((self.s.phase,self.s.token,self.s.centered),('hold','',False))
        self.s.executor.submit.assert_not_called()

    def test_atomic_speed_rejection_and_timeout(self):
        self.single()
        self.hw.motor._call.side_effect=RuntimeError('ERR stick stability pending')
        self.send()
        self.assertEqual(self.s.phase,'checking')
        self.s.started-=13
        with self.assertRaises(RuntimeError):
            self.send()
        self.hw.motor._call.assert_called_once()

    def test_unknown_rejection_is_terminal(self):
        self.single()
        self.hw.motor._call.side_effect=RuntimeError('ERR stick not ready or duplicate')
        with self.assertRaisesRegex(RuntimeError,'duplicate'):
            self.send()
        self.hw.motor._call.assert_called_once()

    def test_no_recovery_on_unrelated_gate_change(self):
        self.single()
        self.s.inspect.return_value.update(stick_ready=False)
        with self.assertRaises(RuntimeError):
            self.send()
        self.hw.motor._call.assert_not_called()

    def test_hold_does_not_expire_finished_model_or_start_motion(self):
        job=self.begin_swing()
        job.set_result(('RR',stick.time.monotonic()))
        self.land()
        later=stick.time.monotonic()+90
        with patch.object(stick.time,'monotonic',return_value=later):
            # Simulate uninterrupted centered heartbeats while parked.
            self.s.deadline=later+stick.LEASE
            self.send(direction='-')
            self.hw.motor._call.assert_not_called()
            self.send(direction='s')
            self.send(direction='s')
        self.s.planner.publish.assert_called_once_with('w','s')

    def test_startup_never_anticipates(self):
        self.s.key='-'
        self.s.gate=0
        self.s.phase='moving'
        self.s.centered=False
        self.s.inspect.return_value=dict(state='STICK_MOVE',stage_gate=0)
        self.send()
        self.send()
        self.s.inspect.return_value=dict(state='STICK_IDLE',stage_gate=1)
        self.send()
        self.send()
        self.s.executor.submit.assert_not_called()
        self.hw.motor._call.assert_not_called()
