# 功能与用途：验证独立诊断白名单和硬件就绪条件，不接触实机。
from contextlib import nullcontext
from unittest import TestCase
from unittest.mock import Mock, patch

from controllers.r5 import service as motor
from coordination import job, ownership
from monitoring import device


class DeviceBoundary(TestCase):
    def test_motor_once_rechecks_task_age_and_never_replays_unknown(self):
        from coordination import motor_only as once
        args = dict(profile='pair-v2', keys='a', session='123-1', run=4, isolated=False)
        with patch.object(once, 'reference', return_value=('left','-', '/verified.csv')) as reference, \
                patch.object(once.emergency, 'require_clear'), patch.object(motor, 'ensure_other_stopped'), \
                patch.object(once, 'control_lock', return_value=nullcontext()), patch.object(once, 'run_dir'), \
                patch.object(job, 'read_state', return_value=dict(active=False)) as task, \
                patch.object(motor, 'status') as status, patch.object(once, 'ready'), patch.object(once, 'check_outputs') as gas, \
                patch.object(once.time, 'monotonic', return_value=10), patch.object(motor, '_call') as rpc:
            with self.assertRaises(RuntimeError):
                once.start(args, None, 7)
            task.return_value = dict(active=True)
            with self.assertRaises(RuntimeError):
                once.start(args, None, 10)
            task.return_value = dict(active=False)
            gas.side_effect = RuntimeError('relay')
            with self.assertRaises(RuntimeError):
                once.start(args, None, 10)
            rpc.assert_not_called()
            gas.side_effect = None
            rpc.side_effect = TimeoutError()
            result = once.start(args, None, 10)
            self.assertTrue(result['unknown'])
            rpc.assert_called_once_with('motor-once 123-1 4 left - /verified.csv')
            rpc.reset_mock()
            rpc.side_effect = None
            rpc.return_value = 'OK'
            args.update(keys='s', cycles=4)
            reference.return_value = ('backward', '4', '/four.csv')
            status.return_value = {}
            with self.assertRaises(RuntimeError):
                once.start(args, None, 10)
            rpc.assert_not_called()
            status.return_value = dict(motor_cycles_revision=1)
            self.assertTrue(once.start(args, None, 10)['ok'])
            reference.assert_called_with('pair-v2', 's', 4)
            rpc.assert_called_once_with('motor-once 123-1 4 backward 4 /four.csv')

    def test_motor_only_outputs_are_read_only_and_pressure_independent(self):
        from coordination.motor_only import verify_outputs
        off = dict(coils=[False]*8, stage=dict(active=False, monotonic_s=5.0),
                   biped_stage=dict(active=False), relay_age_s=.2, relay_error='')
        verify_outputs(off, 5.1, 1.2)
        for change in (dict(coils=[True]+[False]*7), dict(coils=[False]*7), dict(relay_age_s=1.2),
                       dict(relay_error='timeout'), dict(biped_stage=dict(active=True))):
            with self.assertRaises(RuntimeError):
                verify_outputs(dict(off, **change), 5.1, 1.2)

    def test_motor_once_stop_cannot_target_a_new_run(self):
        request = dict(command='motor_hold', args=dict(session='123-456', run=9), expected_job=None)
        running = dict(stage_session='123-456', stage_run=9, stage_active=True, stage_profile='r5_motor_once')
        held = dict(running, stage_active=False, state='CURRENT_HOLD')
        with patch.object(job, 'status', return_value=dict(active=False)), \
                patch.object(ownership, 'control_lock', return_value=nullcontext()), \
                patch.object(motor, 'require_family'), patch.object(motor, 'call', return_value='OK') as call, \
                patch.object(motor, 'status', side_effect=[running, held]):
            self.assertTrue(device.execute(request)['ok'])
            call.assert_called_once_with('motor-once-hold 123-456 9')

    def test_independent_next_uses_exact_gate(self):
        api = Mock()
        args = dict(session='123-1', run=1, gate=4, profile='r5_biped')
        current = dict(stage_active=True, stage_ready=True, stage_run=1, stage_gate=3, stage_profile='r5_biped')
        with self.assertRaisesRegex(RuntimeError, '等待点'):
            device.checked_next(api, current, args)
        api.call.assert_not_called()
        current['stage_gate'] = 4
        self.assertTrue(device.checked_next(api, current, args)['ok'])
        api.call.assert_called_once_with('biped-next 123-1 1 4')

    def test_start_is_refused_if_suction_has_outputs_or_a_permission(self):
        idle = dict(coils=[False]*8, stage=dict(active=False), biped_stage=dict(active=False))
        device.require_gas_idle(idle)
        for sample in (dict(idle, coils=[True]+[False]*7), dict(idle, biped_stage=dict(active=True))):
            with self.assertRaises(RuntimeError):
                device.require_gas_idle(sample)

    def test_suction_monitor_can_stop_with_a_latched_fault_and_outputs_off(self):
        faulted = dict(coils=[False]*8, stage=dict(active=False, fault='pressure'),
                       biped_stage=dict(active=False), pressure_monitor_error='sensor')
        with self.assertRaises(RuntimeError):
            device.require_gas_idle(faulted)
        device.require_gas_idle(faulted, stopping_monitor=True)
        for sample in (dict(faulted, coils=[True]+[False]*7), dict(faulted, relay_error='unknown'),
                       dict(faulted, biped_stage=dict(active=True))):
            with self.subTest(sample=sample), self.assertRaises(RuntimeError):
                device.require_gas_idle(sample, stopping_monitor=True)

    def test_active_combined_job_blocks_manual_device_changes(self):
        with patch.object(job, 'status', return_value=dict(active=True, job='example')), \
                patch.object(ownership, 'control_lock', return_value=nullcontext()), \
                patch.object(motor, 'status') as status, patch.object(device, 'command_result') as command:
            with self.assertRaisesRegex(RuntimeError, '已有联合任务'):
                device.execute(dict(command='gas_vent', args={'cup':4}, expected_job='example'))
            status.assert_not_called()
            command.assert_not_called()

    def test_independent_hold_checks_run_and_requires_current_hold_readback(self):
        request = dict(command='motor_hold', args=dict(session='123-456', run=9), expected_job=None)
        running = dict(stage_session='123-456', stage_run=9, stage_active=True, stage_profile='r5_biped')
        held = dict(stage_session='123-456', stage_active=False, state='CURRENT_HOLD')
        with patch.object(job, 'status', return_value=dict(active=False)), \
                patch.object(ownership, 'control_lock', return_value=nullcontext()), \
                patch.object(motor, 'require_family'), patch.object(motor, 'call', return_value='OK') as call, \
                patch.object(motor, 'status', side_effect=[dict(running, stage_run=8), running, held,
                                                         running, dict(held, stage_session='999-9')]):
            with self.assertRaisesRegex(RuntimeError, '分段已变化'):
                device.execute(request)
            call.assert_not_called()
            self.assertTrue(device.execute(request)['ok'])
            call.assert_called_once_with('hold')
            self.assertTrue(device.execute(request)['unknown'])
