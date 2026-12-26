# 功能与用途：自动化回归：检查网页监控的网页控制工作进程的受约束请求处理，用于板端或隔离测试环境中的功能验证。
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from coordination import board, job, manual_control
from monitoring.worker import execute


class ReuseExistingController(unittest.TestCase):
    def test_start_uses_existing_supported_manual_job(self):
        with patch.object(job, 'status', return_value=dict(active=False, job=None)), patch.object(job, 'start', return_value={'active':True}) as start:
            self.assertTrue(execute(dict(op='start', steps=4, expected_job=None))['ok'])
            start.assert_called_once_with(manual=True, supported_test=True, steps=4)

    def test_relay_start_forwards_explicit_auto_advance(self):
        payload = dict(op='start', profile='single_four', cycles=None, confirmed=True,
                       expected_job=None, auto_advance=True)
        with patch.object(job, 'status', return_value=dict(active=False, job=None)), \
                patch.object(job, 'start', return_value=dict(active=True, auto_advance=True)) as start:
            self.assertIn('自动准备姿态', execute(payload)['message'])
            start.assert_called_once_with(manual=True, supported_test=True, steps=4, lift70=False,
                                          auto_advance=True)

    def test_pid_trial_uses_the_existing_70_degree_control_path(self):
        for profile, extra in (('single_four70', {}), ('single_four70_pid', dict(pid_trial=True))):
            payload = dict(op='start', profile=profile, cycles=None, confirmed=True, expected_job=None)
            with self.subTest(profile=profile), \
                    patch.object(job, 'status', return_value=dict(active=False, job=None)), \
                    patch.object(job, 'start', return_value=dict(active=True)) as start:
                self.assertTrue(execute(payload)['ok'])
                start.assert_called_once_with(manual=True, supported_test=True, steps=4, lift70=True, **extra)

    def test_single_swing_start_uses_its_own_p003_task_without_pid_or_auto(self):
        payload = dict(op='start', profile='single_swing70', cycles=None, confirmed=True, expected_job=None)
        with patch.object(job, 'status', return_value=dict(active=False, job=None)), \
                patch.object(job, 'start', return_value=dict(active=True, mode='manual_single_swing')) as start:
            self.assertTrue(execute(payload)['ok'])
            start.assert_called_once_with(manual=True, supported_test=True, steps=4, lift70=False,
                                          swing_advance=True)

    def test_single_swing_preflight_uses_independent_reference_and_native_p003_capability(self):
        payload = dict(op='preflight', profile='single_swing70', expected_job=None)
        plan = SimpleNamespace(path='single-swing/reference.csv', sha='independent-source', indices=(10, 20, 30, 40, 50))
        motor = dict(r5_single_swing_revision=1, r5_single_swing_config_ready=True)
        with patch.object(job, 'status', return_value=dict(active=False, job=None)), \
                patch.object(board, 'load_single_swing_plan', return_value=plan) as load, \
                patch.object(board, 'load_plan') as old_load, \
                patch.object(board, 'require_single_swing_motor') as require_native, \
                patch.object(board.Board, 'installed') as installed:
            installed.return_value.__enter__.return_value.preflight.return_value = ({}, motor, {})
            result = execute(payload)
        load.assert_called_once_with()
        old_load.assert_not_called()
        require_native.assert_called_once_with(motor)
        self.assertTrue(result['ok'])
        self.assertIn('P003', result['message'])
        self.assertIn('Kp30/Kd0.4', result['output'])
        self.assertIn('14段', result['output'])
        self.assertNotIn('35%', result['output'])

    def test_single_swing_preflight_rejects_missing_native_support(self):
        payload = dict(op='preflight', profile='single_swing70', expected_job=None)
        plan = SimpleNamespace(path='single-swing/reference.csv', sha='fixture', indices=(10, 20, 30, 40, 50))
        with patch.object(job, 'status', return_value=dict(active=False, job=None)), \
                patch.object(board, 'load_single_swing_plan', return_value=plan), \
                patch.object(board, 'require_single_swing_motor', side_effect=RuntimeError('新任务能力未就绪')), \
                patch.object(board.Board, 'installed') as installed:
            installed.return_value.__enter__.return_value.preflight.return_value = ({}, {}, {})
            with self.assertRaisesRegex(RuntimeError, '能力未就绪'):
                execute(payload)

    def test_pid_preflight_reports_all_three_legs_to_the_remote_console(self):
        payload = dict(op='preflight', profile='single_four70_pid', expected_job=None)
        plan = SimpleNamespace(path='lift70.csv', sha='fixture', indices=(10, 20))
        motor = dict(log='r5.csv', control_sample=dict(t_s=1.), async_csv=dict(error='none'),
                     r5_pid70_trial_revision=5, r5_pid70_three_leg_35_trial_config_ready=True)
        with patch.object(job, 'status', return_value=dict(active=False, job=None)), \
                patch.object(board, 'load_plan', return_value=plan) as load, \
                patch.object(board.Board, 'installed') as installed:
            installed.return_value.__enter__.return_value.preflight.return_value = ({}, motor, {})
            result = execute(payload)
        load.assert_called_once_with(4, lift70=True)
        self.assertTrue(result['ok'])
        self.assertIn('左前 J2＋右前 J6＋右后 J14', result['message'])
        self.assertIn('左前 J2＋右前 J6＋右后 J14', result['output'])
        self.assertIn('均减弱35%', result['message'])
        self.assertIn('均减弱35%', result['output'])

    def test_g2_start_maps_to_same_joint_task_as_cli(self):
        payload = dict(op='start', profile='pair_g2', cycles=2, confirmed=True, expected_job=None)
        with patch.object(job, 'status', return_value=dict(active=False, job=None)), patch.object(job, 'start', return_value={'active':True}) as start:
            self.assertTrue(execute(payload)['ok'])
            start.assert_called_once_with(manual=True, supported_test=True, biped=True, cycles=2, lift_deg=60,
                                          swing_deg=25, biped_timing='g2')

    def test_free_start_uses_the_same_full_round_as_cli(self):
        from coordination.free_plan import parse_keys

        payload = dict(op='start', profile='free_combined', keys='2w', cycles=None, confirmed=True, expected_job=None)
        with patch.object(job, 'status', return_value=dict(active=False, job=None)), patch.object(job, 'start_free', return_value={'active':True}) as start:
            self.assertTrue(execute(payload)['ok'])
            start.assert_called_once_with(parse_keys('2w'))
            self.assertEqual(start.call_args.args[0].order, (1,2,0,3))
            self.assertTrue(execute(dict(payload, keys='1d',free_variant='30-standard'))['ok'])
            self.assertEqual(start.call_args.args[0], parse_keys('1d', '30-standard'))

    def test_expired_device_command_is_rejected_before_dispatch(self):
        from monitoring import device

        with patch.object(device, 'execute') as dispatch:
            with self.assertRaisesRegex(RuntimeError, '过期'):
                execute(dict(op='device', received_at=time.monotonic()-5))
            dispatch.assert_not_called()

    def test_old_offer_and_old_requests_do_not_send_enter(self):
        current = dict(job='a'*32, active=True, manual=dict(step=4, offer='new', ready=True))
        with patch.object(job, 'status', return_value=current), patch.object(manual_control, 'request_advance') as advance:
            a = execute(dict(op='next', job=current['job'], step=4, offer='old', received_at=time.monotonic()))
            b = execute(dict(op='next', job=current['job'], step=4, offer='new', received_at=time.monotonic()-2))
            self.assertFalse(a['dispatched'])
            self.assertFalse(b['dispatched'])
            advance.assert_not_called()

    def test_single_swing_next_cannot_be_replayed_with_the_old_four_leg_mode(self):
        current = dict(job='a'*32, active=True, mode='manual_single_swing',
                       manual=dict(step=13, offer='last-swing', ready=True))
        request = dict(op='next', job=current['job'], step=13, offer='last-swing',
                       received_at=time.monotonic(), mode='manual_four_legs')
        with patch.object(job, 'status', return_value=current), \
                patch.object(manual_control, 'request_advance', return_value=dict(accepted=True)) as advance:
            self.assertFalse(execute(request)['dispatched'])
            advance.assert_not_called()
            self.assertTrue(execute(dict(request, mode='manual_single_swing'))['ok'])
            advance.assert_called_once_with(current)

    def test_stop_is_bound_to_job_and_unconfirmed_hold_is_not_reported_as_success(self):
        with patch.object(job, 'status', return_value=dict(active=True)), patch.object(job, 'stop', return_value=dict(hold_checked=False)) as stop:
            self.assertFalse(execute(dict(op='stop', job='a'*32))['ok'])
            stop.assert_called_once_with(expected_job='a'*32)

    def test_historical_fault_does_not_report_a_confirmed_stop_as_failed(self):
        stopped = dict(active=False, phase='FAULT', motor_requested=True, hold_checked=True, suction_retired=True)
        for state, expected in ((stopped, True), (dict(stopped, suction_retired=False), False),
                                (dict(stopped, phase='INTERRUPTED'), False)):
            with self.subTest(state=state), patch.object(job, 'status', return_value=state), \
                    patch.object(job, 'stop', return_value=state):
                self.assertIs(execute(dict(op='stop', job='a'*32))['ok'], expected)
