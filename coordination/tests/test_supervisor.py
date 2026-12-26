# 功能与用途：自动化回归：检查联合控制的联合工作进程监护、故障记录与保持，用于板端或隔离测试环境中的功能验证。
import json
import os
from pathlib import Path
import signal
import tempfile
import unittest
from unittest.mock import patch
import uuid

from fixture import Rig, board
from coordination import job, ownership


class CombinedSupervisor(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory=Path(tmp.name)
        self.rig=Rig()
        self.anchor=self.rig.anchor()
        self.journal=job.Journal(self.directory,dict(job=uuid.uuid4().hex,phase='STARTING',active=True,
            reason='',motor_requested=False,suction_requests=[],log=str(self.directory/'events.jsonl')))
        self.journal.publish()
        for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
            self.addCleanup(signal.signal,sig,signal.getsignal(sig))

    def supervise(self, drive, cleanup):
        with patch.object(job,'freeze_owned_motor',return_value=(True,'模拟电机已保持')) as hold, \
             patch.object(job,'retire_suction',return_value=(True,'模拟许可已取消')) as cancel, \
             ownership.control_lock(exclusive=True,directory=self.directory):
            job.supervise(self.journal,None,self.anchor,drive)
            self.assertEqual(hold.call_count,int(cleanup))
            self.assertEqual(cancel.call_count,int(cleanup))
        return job.status(self.directory)

    def test_journal_keeps_native_pd_sample_and_accepts_legacy_status(self):
        motor=self.rig.motor_status()
        sample=dict(revision=1,t_s=2.,source_index=12,stage_run=4,stage_gate=1,phase='lift',
                    model_q_rad=[.1]*16,q_ref_rad=[.2]*16,model_dq_rad_s=[.3]*16,
                    dq_ref_rad_s=[.5]*16,kp=[20.]*16,kd=[.4]*16,p_nm=[2.]*16,d_nm=[.08]*16,
                    tau_load_nm=[-1.]*16,tau_source_nm=[0.]*16,predicted_nm=[1.08]*16,
                    feedback_fresh=[1]*16)
        motor.update(control_sample=sample,wire_kp=[20.]*16,wire_kd=[.4]*16,
                     torque_demand_nm=[1.08]*16,torque_command_nm=[-1.]*16,
                     j2_lift_bias_delta_nm=1.2,j6_lift_bias_delta_nm=0.,j14_lift_bias_delta_nm=-1.8)
        self.journal.observe('SWING_FL',motor,self.rig.gas_status(),None)
        row=json.loads(Path(self.journal.state['log']).read_text(encoding='utf-8').splitlines()[-1])
        self.assertEqual(row['motor']['control_sample'],sample)
        self.assertEqual(row['motor']['wire_kp'],[20.]*16)
        self.assertEqual(row['motor']['wire_kd'],[.4]*16)
        self.assertEqual(row['motor']['feedback_fresh_axes'],[1]*16)
        self.assertEqual(row['motor']['j2_lift_bias_delta_nm'],1.2)
        self.assertEqual(row['motor']['j6_lift_bias_delta_nm'],0.)
        self.assertEqual(row['motor']['j14_lift_bias_delta_nm'],-1.8)
        # An old backend must neither fail logging nor retain a newer sample.
        self.journal.observe('WAIT_LEGACY',self.rig.motor_status(),self.rig.gas_status(),None)
        self.assertNotIn('control_sample',self.journal.state['motor'])
        self.assertNotIn('j14_lift_bias_delta_nm',self.journal.state['motor'])

    def test_journal_keeps_cycle_timing_and_accepts_legacy_status(self):
        motor=self.rig.motor_status()
        timing=dict(revision=1,capacity=4,events_seen=1,events_stored=1,
                    events_not_stored=0,deadline_gap_count=1,
                    last_cycle=dict(complete=True,csv_ms=.4),
                    events=[dict(reason='gap',previous_cycle=dict(csv_ms=25.),
                                 fault_cycle=dict(raw_dt_ms=32.,wake_extra_ms=3.3))])
        scheduler=dict(revision=1,enabled=True,stationary_only=True,requested_priority=10,
                       verified_at_start=True,policy_at_start='SCHED_RR',priority_at_start=10)
        motor.update(cycle_timing=timing,fault_last_reason='gap',fault_count=1,fault_since_s=2.,
                     scheduler_trial=scheduler,async_csv=dict(revision=1,accepted_cycles=20,streamed_cycles=19,
                                                             queued_cycles=1,error='none'))
        self.journal.observe('FAULT',motor,self.rig.gas_status(),None)
        row=json.loads(Path(self.journal.state['log']).read_text(encoding='utf-8').splitlines()[-1])
        self.assertEqual(row['motor']['cycle_timing'],timing)
        self.assertEqual(row['motor']['fault_last_reason'],'gap')
        self.assertEqual(row['motor']['fault_count'],1)
        self.assertEqual(row['motor']['fault_since_s'],2.)
        self.assertEqual(row['motor']['scheduler_trial'],scheduler)
        self.assertEqual(row['motor']['async_csv'],motor['async_csv'])
        self.journal.observe('WAIT_LEGACY',self.rig.motor_status(),self.rig.gas_status(),None)
        self.assertNotIn('cycle_timing',self.journal.state['motor'])
        self.assertNotIn('fault_count',self.journal.state['motor'])
        self.assertNotIn('scheduler_trial',self.journal.state['motor'])
        self.assertNotIn('async_csv',self.journal.state['motor'])

    def test_worker_killed_during_motion_is_joined_before_hold(self):
        def killed(j,*_):
            j.state.update(phase='BODY_SHIFT',motor_requested=True)
            j.publish()
            os.kill(os.getpid(),signal.SIGKILL)
        state=self.supervise(killed,True)
        self.assertEqual(state['phase'],'FAULT')
        self.assertFalse(state['active'])

    def test_missing_worker_heartbeat_triggers_latched_hold(self):
        def frozen(j,*_):
            j.state.update(phase='SWING_FL',motor_requested=True)
            j.publish()
            os.kill(os.getpid(),signal.SIGSTOP)
        with patch.object(job,'MONITOR_LIMIT_S',.12):
            state=self.supervise(frozen,True)
        self.assertIn('心跳超时',state['reason'])
        self.assertEqual(state['phase'],'FAULT')

    def test_stop_interrupts_a_blocked_transaction_without_waiting_for_modbus(self):
        def stopping(j,*_):
            j.state.update(phase='SEND_RELEASE',motor_requested=True)
            j.publish()
            job.stop_file(j.directory,j.state['job']).touch()
            signal.pause()
        state=self.supervise(stopping,True)
        self.assertEqual(state['phase'],'STOPPED')

    def test_old_stop_marker_cannot_stop_another_job(self):
        job.stop_file(self.directory,uuid.uuid4().hex).touch()
        def done(j,*_):
            j.state.update(phase='COMPLETE',motor_requested=True)
            j.publish()
            return 0
        self.assertEqual(self.supervise(done,False)['phase'],'COMPLETE')

    def test_orphan_record_is_never_reported_as_running_or_resumed(self):
        state=job.status(self.directory)
        self.assertEqual(state['phase'],'INTERRUPTED')
        self.assertFalse(state['active'])

    def test_exclusive_job_rejects_duplicate_start_and_manual_writes(self):
        with patch.object(ownership,'run_dir',return_value=self.directory), \
             patch.object(board.motor,'_call',return_value='OK fixture') as wire, \
             patch.object(board.manual,'_call',side_effect=AssertionError('unexpected gas write')), \
             ownership.control_lock(exclusive=True):
            with self.assertRaises(BlockingIOError):
                with ownership.control_lock(exclusive=True):self.fail('duplicate start')
            with self.assertRaises(BlockingIOError):board.motor.call('stage-next s 1 2')
            with self.assertRaises(BlockingIOError):board.manual.call('vent',[4],self.rig.settings)
            self.assertEqual(board.motor.call('hold'),'OK fixture')
            self.assertEqual(board.motor.call('status'),'OK fixture')
            self.assertEqual(wire.call_count,2)
