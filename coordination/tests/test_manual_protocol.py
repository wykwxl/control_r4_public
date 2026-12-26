# 功能与用途：自动化回归：检查联合控制的人工许可的一次性、身份绑定及停止协议，用于板端或隔离测试环境中的功能验证。
"""One-use operator permits, no queue, bound stop and parseable telemetry."""
import json
import os
from pathlib import Path
import signal
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import uuid

from fixture import Rig
from coordination import job
from coordination.manual_control import OperatorGate, request_advance
from coordination.sequence import Interlock, feedback


class ManualProtocol(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory=Path(temp.name)
        self.now=100.
        self.journal=job.Journal(self.directory,dict(job=uuid.uuid4().hex,mode='manual_one_leg',
            phase='STARTING',active=True,reason='',motor_requested=False,suction_requests=[],log=str(self.directory/'events.jsonl')))
        self.gate=OperatorGate(self.journal,lambda:self.now)
        self.gate.begin(0)
        self.gate.offer(True,'')

    def request(self, **changes):
        state=self.journal.state
        result=dict(action='advance',job=state['job'],step=state['manual']['step'],
                    offer=state['manual']['offer'],request_id=uuid.uuid4().hex,sent_at=self.now)
        result.update(changes)
        return result

    def test_each_offer_is_accepted_only_once_and_cannot_chain_to_next_step(self):
        request=self.request()
        self.assertTrue(self.gate.handle(request)['accepted'])
        self.assertFalse(self.gate.handle(request)['accepted'])
        self.gate.begin(1);self.gate.offer(True,'')
        self.assertFalse(self.gate.handle(request)['accepted'])
        self.assertEqual(self.journal.state['manual']['state'],'WAIT_OPERATOR')
        self.assertTrue(self.gate.handle(self.request())['accepted'])

    def test_press_before_ready_never_becomes_a_future_advance(self):
        self.gate.offer(False,'not ready')
        early=self.request()
        self.assertFalse(self.gate.handle(early)['accepted'])
        self.gate.offer(True,'')
        self.assertFalse(self.gate.handle(early)['accepted'])
        self.assertTrue(self.gate.handle(self.request())['accepted'])

    def test_revoked_then_recovered_offer_requires_a_new_button(self):
        old=self.request()
        self.gate.offer(False,'transient condition')
        self.gate.offer(True,'')
        self.assertNotEqual(old['offer'],self.journal.state['manual']['offer'])
        self.assertFalse(self.gate.handle(old)['accepted'])
        self.assertTrue(self.gate.handle(self.request())['accepted'])

    def test_wrong_job_step_and_future_or_expired_requests_are_rejected(self):
        for change in (dict(job=uuid.uuid4().hex),dict(step=5),dict(sent_at=98.),dict(sent_at=101.)):
            with self.subTest(change=change):
                self.assertFalse(self.gate.handle(self.request(**change))['accepted'])
        self.assertTrue(self.gate.handle(self.request())['accepted'])

    def test_malformed_requests_do_not_break_the_journal_or_consume_the_offer(self):
        requests=[None,[],{},self.request(step=True),self.request(sent_at=float('nan')),
                  self.request(request_id={'bad':float('nan')})]
        for request in requests:
            with self.subTest(request=request):
                self.assertFalse(self.gate.handle(request)['accepted'])
        for line in (self.directory/'events.jsonl').read_text().splitlines():json.loads(line)
        self.assertTrue(self.gate.handle(self.request())['accepted'])

    def test_human_wait_has_no_action_expiry_and_elapsed_time_is_separate(self):
        self.now+=120.
        self.gate.offer(True,'')
        self.assertTrue(self.gate.handle(self.request())['accepted'])
        self.assertEqual(self.journal.state['manual']['waiting_s'],120.)

    def test_busy_requests_are_rejected_instead_of_queued(self):
        request=self.request()
        self.gate.accepting=False
        self.assertFalse(self.gate.handle(request)['accepted'])
        self.assertIn('未排队',self.journal.state['operator_last_rejected']['reason'])
        with self.assertRaisesRegex(RuntimeError,'未发送Enter'):
            request_advance(self.journal.state,self.directory)

    def test_auto_release_waits_for_live_ready_and_checks_stop_before_accepting(self):
        self.journal.state.update(mode='manual_four_legs', steps=4, auto_advance=True)
        motor = dict(state='STAGE_WAIT', error_deg=0., gate_reason='stable_dwell')
        check = Mock(side_effect=(False, True))
        control = SimpleNamespace(inspect=Mock(return_value=(motor, {})), sleep=Mock(),
                                  checkpoint=Mock(side_effect=Interlock('停止推进')))
        with self.assertRaisesRegex(Interlock, '停止推进'):
            self.gate.wait(control, 2, check)
        self.assertEqual(check.call_count, 2)
        control.sleep.assert_called_once()
        current = self.journal.state['manual']
        self.assertIs(current['automatic'], True)
        self.assertIs(current['ready'], False)
        self.assertIsNone(current['offer'])
        self.assertIsNone(self.journal.state['action'])
        self.assertFalse(self.gate.handle(self.request())['accepted'])

    def test_lost_operator_ack_does_not_replay_or_revoke_the_accepted_step(self):
        request=self.request()
        class LostReply:
            def __init__(self):self.read=False
            def recvmsg(self,_):
                if self.read:raise BlockingIOError()
                self.read=True
                return json.dumps(request).encode(),[],0,'\0test-client'
            def sendto(self,*_):raise OSError('lost ack')
        self.gate.socket=LostReply()
        self.assertTrue(self.gate.service_pending())
        self.assertEqual(self.journal.state['manual']['state'],'EXECUTING')
        self.assertFalse(self.gate.handle(request)['accepted'])
        self.gate.socket=None

    def test_ui_stop_is_bound_to_its_job(self):
        self.journal.publish()
        with patch.object(job,'status',return_value=self.journal.state),self.assertRaisesRegex(Interlock,'另一任务'):
            job.stop(self.directory,expected_job=uuid.uuid4().hex)
        self.assertFalse(job.stop_file(self.directory,self.journal.state['job']).exists())

    def test_nonfinite_pressure_is_logged_as_null_but_feedback_still_rejects_it(self):
        rig=Rig()
        motor,gas=rig.motor_status(),rig.gas_status()
        gas['pressures']['16']['pressure_kpa']=float('nan')
        self.journal.observe('MANUAL_WAIT',motor,gas,None)
        self.assertIsNone(self.journal.state['pressures']['16']['kpa'])
        json.loads((self.directory/'state.json').read_text())
        with self.assertRaisesRegex(Interlock,'ID16'):feedback(gas,rig.clock(),rig.policy.values)

    def test_manual_admission_cannot_silently_remove_regular_start_geometry_gate(self):
        with self.assertRaises(Interlock):job.start()
        with self.assertRaises(Interlock):job.start(manual=True,steps=4)
        with self.assertRaises(Interlock):job.start(supported_test=True)
        with self.assertRaises(Interlock):job.start(30.,manual=True,supported_test=True,steps=4)
        with self.assertRaisesRegex(Interlock, '自动推进'):
            job.start(manual=True, supported_test=True, steps=4, lift70=True, auto_advance=True)
        with self.assertRaisesRegex(Interlock, '自动推进'):
            job.start(30., manual=True, steps=4, auto_advance=True)
        with self.assertRaisesRegex(Interlock, 'PID采集'):
            job.start(manual=True, supported_test=True, steps=4, pid_trial=True)
        with self.assertRaisesRegex(Interlock, 'PID采集'):
            job.start(30., manual=True, steps=4, lift70=True, pid_trial=True)

    def test_cli_requires_explicit_admission_and_json_does_not_start_a_keyboard_loop(self):
        import contextlib
        import io
        from coordination.cli import main
        from coordination import manual_ui
        with contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()), \
             patch.object(job,'start',return_value=dict(phase='STARTING',mode='manual_four_legs')) as start, \
             patch.object(manual_ui,'control') as keyboard:
            with self.assertRaises(SystemExit):main(['manual-start','--json'])
            with self.assertRaises(SystemExit):main(['manual-start','--supported-test','--max-foot-error-mm','30','--json'])
            with self.assertRaises(SystemExit):main(['manual-start','--supported-test','--steps','1','--json'])
            with self.assertRaises(SystemExit):main(['manual-start','--supported-test','--steps','2','--json'])
            with self.assertRaises(SystemExit):main(['manual-start','--supported-test','--pid-variant','j6_kp28','--json'])
            start.assert_not_called()
            for flags, options in (
                ([], dict(lift70=False)),
                (['--lift70'], dict(lift70=True)),
                (['--swing-advance'], dict(lift70=False, swing_advance=True)),
                (['--pid-trial'], dict(lift70=True, pid_trial=True)),
                (['--pid-trial','--pid-variant','baseline'], dict(lift70=True, pid_trial=True, pid_variant='baseline')),
                (['--pid-trial','--pid-variant','three_leg_bias35'], dict(lift70=True, pid_trial=True, pid_variant='three_leg_bias35')),
                (['--pid-trial','--pid-variant','three_leg_bias'], dict(lift70=True, pid_trial=True, pid_variant='three_leg_bias')),
                (['--pid-trial','--pid-variant','front_bias75'], dict(lift70=True, pid_trial=True, pid_variant='front_bias75')),
                (['--pid-trial','--pid-variant','j2_bias75'], dict(lift70=True, pid_trial=True, pid_variant='j2_bias75')),
                (['--pid-trial','--pid-variant','j6_bias75'], dict(lift70=True, pid_trial=True, pid_variant='j6_bias75')),
                (['--pid-trial','--pid-variant','j6_kp28'], dict(lift70=True, pid_trial=True, pid_variant='j6_kp28')),
                (['--auto-advance'], dict(lift70=False, auto_advance=True)),
            ):
                with self.subTest(flags=flags):
                    start.reset_mock()
                    main(['manual-start', '--supported-test', '--json', *flags])
                    start.assert_called_once_with(None, manual=True, supported_test=True, steps=4, **options)
            keyboard.assert_not_called()

    def test_manual_wait_worker_loss_is_supervised_and_retires_the_offer(self):
        for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
            self.addCleanup(signal.signal,sig,signal.getsignal(sig))
        def stalled(journal,*_):
            journal.state['phase']='MANUAL_WAIT'
            journal.publish()
            os.kill(os.getpid(),signal.SIGSTOP)
        rig=Rig()
        with patch.object(job,'MONITOR_LIMIT_S',.12), \
             patch.object(job,'freeze_owned_motor',return_value=(True,'held')), \
             patch.object(job,'retire_suction',return_value=(True,'retired')), \
             job.control_lock(exclusive=True,directory=self.directory):
            job.supervise(self.journal,None,rig.anchor(),stalled)
        self.assertEqual(self.journal.state['phase'],'FAULT')
        self.assertIn('心跳超时',self.journal.state['reason'])
        self.assertFalse(self.journal.state['manual']['ready'])

    def test_healthy_manual_wait_heartbeat_is_independent_of_human_buttons(self):
        for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
            self.addCleanup(signal.signal,sig,signal.getsignal(sig))
        def waiting(journal,*_):
            end=time.monotonic()+.35
            while time.monotonic()<end:
                journal.state['phase']='MANUAL_WAIT'
                journal.publish()
                time.sleep(.03)
            journal.state['phase']='COMPLETE'
            journal.publish()
            return 0
        rig=Rig()
        with patch.object(job,'MONITOR_LIMIT_S',.12), \
             patch.object(job,'freeze_owned_motor') as held,patch.object(job,'retire_suction') as retired, \
             job.control_lock(exclusive=True,directory=self.directory):
            job.supervise(self.journal,None,rig.anchor(),waiting)
        self.assertEqual(self.journal.state['phase'],'COMPLETE')
        held.assert_not_called();retired.assert_not_called()
