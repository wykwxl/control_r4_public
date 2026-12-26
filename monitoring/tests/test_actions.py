# 功能与用途：自动化回归：检查网页监控的网页请求的任务身份绑定与重复操作拒绝，用于板端或隔离测试环境中的功能验证。
import threading
import time
import unittest
import uuid

from monitoring.actions import Actions, validate
from monitoring.catalog import display_catalog


BOOT = 'boot'
JOB = '1'*32


def request(op='next', **kw):
    value = dict(request_id=uuid.uuid4().hex, boot_id=BOOT, op=op)
    value.update(dict(job=JOB, step=4, offer='offer') if op == 'next' else
                 dict(job=JOB) if op == 'stop' else dict(steps=4, expected_job=None))
    value.update(kw)
    return value


def finished(manager, key):
    until = time.monotonic()+3
    while time.monotonic() < until:
        result = manager.get(key)
        if result['status'] != 'PENDING':
            return result
        time.sleep(.01)
    raise AssertionError('worker did not finish')


class OperatorActions(unittest.TestCase):
    def manager(self, runner, snapshot=lambda: dict(collector_age_s=0.)):
        result = Actions(BOOT, snapshot, runner)
        self.addCleanup(result.close)
        return result

    def test_same_request_is_not_replayed_and_same_id_cannot_change_intent(self):
        calls = []
        a = self.manager(lambda r: calls.append(r) or dict(ok=True))
        r = request()
        a.submit(r); finished(a, r['request_id']); a.submit(r)
        self.assertEqual(len(calls), 1)
        with self.assertRaises(ValueError):
            a.submit(dict(r, step=5))
        with self.assertRaises(ValueError):
            a.submit(request())

    def test_stop_does_not_wait_for_blocked_next_request(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        def run(r):
            if r['op'] == 'next':
                entered.set(); release.wait(3)
            return dict(ok=True)
        a = self.manager(run)
        next_request = request(); a.submit(next_request)
        self.assertTrue(entered.wait(1))
        stop = request('stop'); a.submit(stop)
        self.assertTrue(finished(a, stop['request_id'])['result']['ok'])
        self.assertEqual(a.get(next_request['request_id'])['status'], 'PENDING')
        release.set(); finished(a, next_request['request_id'])

    def test_independent_hold_has_priority_only_with_a_bound_run(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)

        def run(r):
            if r['op'] == 'start':
                entered.set()
                release.wait(3)
            return dict(ok=True)

        a = self.manager(run)
        blocked = request('start')
        a.submit(blocked)
        self.assertTrue(entered.wait(1))
        hold = dict(op='device', request_id=uuid.uuid4().hex, boot_id=BOOT, expected_job=None,
                    command='motor_hold', args=dict(session='123-456'), confirmed=True)
        with self.assertRaisesRegex(ValueError, '上一条'):
            a.submit(hold)
        with self.assertRaisesRegex(ValueError, '分段任务'):
            a.submit(dict(hold, args=dict(session='123-456', run=True)))
        a.submit(dict(hold, args=dict(session='123-456', run=9)))
        self.assertTrue(finished(a, hold['request_id'])['result']['ok'])
        self.assertEqual(a.get(blocked['request_id'])['status'], 'PENDING')

    def test_stale_telemetry_refuses_advance_without_consuming_offer_but_allows_stop(self):
        age = [4.]
        a = self.manager(lambda r: dict(ok=True), lambda: dict(collector_age_s=age[0]))
        r = request()
        with self.assertRaises(ValueError):
            a.submit(r)
        age[0] = 0.
        a.submit(r); finished(a, r['request_id'])
        age[0] = 5.
        stop = request('stop'); a.submit(stop)
        self.assertTrue(finished(a, stop['request_id'])['result']['ok'])

    def test_unknown_result_does_not_replay_same_offer(self):
        calls = []
        a = self.manager(lambda r: calls.append(r) or dict(ok=False, unknown=True))
        r = request();a.submit(r)
        self.assertEqual(finished(a, r['request_id'])['status'], 'UNKNOWN')
        with self.assertRaises(ValueError):
            a.submit(request())
        self.assertEqual(len(calls), 1)

    def test_after_stop_intent_same_job_cannot_advance_even_if_stop_ack_is_unknown(self):
        a = self.manager(lambda r: dict(ok=False, unknown=True))
        stop = request('stop');a.submit(stop);finished(a, stop['request_id'])
        with self.assertRaises(ValueError):
            a.submit(request())

    def test_definite_pre_dispatch_rejection_allows_a_new_explicit_request_not_replay(self):
        calls = []
        a = self.manager(lambda r: calls.append(r) or dict(ok=False, dispatched=False))
        first = request();a.submit(first);finished(a, first['request_id'])
        a.submit(first)
        self.assertEqual(len(calls), 1)
        second = request();a.submit(second);finished(a, second['request_id'])
        self.assertEqual(len(calls), 2)

    def test_arbitrary_commands_bad_steps_and_old_monitor_are_rejected(self):
        for r in (request('start', steps=True), request('start', steps=2), request(op='stop', job='not-a-job'),
                  request(op='next', step=18), dict(request(), shell='rm -rf /')):
            with self.subTest(request=r), self.assertRaises(ValueError):
                validate(r)
        a = self.manager(lambda r: self.fail('must not execute'))
        with self.assertRaises(ValueError):
            a.submit(request(boot_id='old'))

    def test_typed_profiles_device_parameters_and_confirmations(self):
        base = dict(request_id=uuid.uuid4().hex, boot_id=BOOT, expected_job=None)
        start = dict(base, op='start', profile='pair_g2', cycles=2, confirmed=True)
        self.assertEqual(validate(start), start)
        device = dict(base, op='device', command='joint_release', args=dict(session='123-456', joint=10), confirmed=True)
        self.assertEqual(validate(device), device)
        for value in (dict(start, confirmed=False), dict(start, cycles='2'), dict(device, args=dict(joint='all')),
                      dict(device, command='shell'), dict(device, args=dict(session='123-456', joint=False)),
                      dict(device, args=dict(session='123-456', joint=10, argv=['bash']))):
            with self.subTest(value=value), self.assertRaises(ValueError):
                validate(value)

    def test_catalog_and_validation_offer_only_current_trials(self):
        catalog = display_catalog()
        self.assertEqual([p['id'] for p in catalog['profiles']],
                         ['single_four', 'single_four70', 'single_four70_pid', 'single_swing70',
                          'pair_default', 'pair_60_25', 'pair_g2'])
        self.assertEqual([p['id'] for p in catalog['motor_trials']], ['single_4', 'pair_default'])
        self.assertEqual([p['id'] for p in catalog['profiles'] if p['auto_advance']], ['single_four'])
        base = dict(request_id=uuid.uuid4().hex, boot_id=BOOT, expected_job=None)
        pid_preflight = dict(base, op='preflight', profile='single_four70_pid', cycles=None)
        self.assertEqual(validate(pid_preflight), pid_preflight)
        swing_preflight = dict(base, op='preflight', profile='single_swing70', cycles=None)
        self.assertEqual(validate(swing_preflight), swing_preflight)
        for profile in ('single_front', 'single_front70', 'single_rear70', 'body', 'pair_60'):
            with self.subTest(profile=profile), self.assertRaises(ValueError):
                validate(dict(base, op='preflight', profile=profile, cycles=2 if profile == 'pair_60' else None))
        with self.assertRaises(ValueError):
            validate(request('start', steps=1))
        with self.assertRaises(ValueError):
            validate(dict(base, op='device', command='motor_trial', args=dict(session='123-456', trial='pair_g2'),
                          confirmed=True))

    def test_auto_advance_is_an_explicit_boolean_for_the_default_relay_only(self):
        start = dict(request_id=uuid.uuid4().hex, boot_id=BOOT, expected_job=None,
                     op='start', profile='single_four', cycles=None, confirmed=True, auto_advance=True)
        self.assertEqual(validate(start), start)
        for bad in (dict(start, auto_advance=1), dict(start, confirmed=False),
                    dict(start, profile='single_four70'), dict(start, profile='single_four70_pid'),
                    dict(start, profile='single_swing70'),
                    dict(start, profile='pair_g2', cycles=2),
                    dict(start, profile='free_combined', keys='1w')):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate(bad)

    def test_biped_can_offer_later_step_without_extending_single_leg_range(self):
        self.assertEqual(validate(request(mode='manual_biped', step=49))['step'], 49)
        with self.assertRaises(ValueError):
            validate(request(mode='manual_four_legs', step=18))

    def test_single_swing_has_exactly_fourteen_manually_released_steps(self):
        self.assertEqual(validate(request(mode='manual_single_swing', step=13))['step'], 13)
        for step in (-1, 14, 17):
            with self.subTest(step=step), self.assertRaises(ValueError):
                validate(request(mode='manual_single_swing', step=step))
        base = dict(request_id=uuid.uuid4().hex, boot_id=BOOT, expected_job=None,
                    op='start', profile='single_swing70', cycles=None, confirmed=True)
        self.assertEqual(validate(base), base)
        for bad in (dict(base, cycles=2), dict(base, confirmed=False), dict(base, keys='1w')):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate(bad)

    def test_motor_only_actions_are_finite_and_bound(self):
        args = dict(session='123-1', run=0, profile='pair-v2', keys='w', isolated=False)
        base = dict(request_id=uuid.uuid4().hex, boot_id=BOOT, expected_job=None, op='device',
                    command='motor_once', args=args, confirmed=True)
        profiles = display_catalog()['motor_once']
        self.assertEqual(sum(map(len, profiles.values())), 27)
        for profile, keys in profiles.items():
            for key in keys:
                request = dict(base, args=dict(args, profile=profile, keys=key))
                self.assertEqual(validate(request), request)
                for cycles in (1, 2, 4):
                    counted = dict(request, args=dict(request['args'], cycles=cycles))
                    if cycles == 1 or key[-1] in 'ws':
                        self.assertEqual(validate(counted), counted)
                    else:
                        with self.assertRaises(ValueError):
                            validate(counted)
        for cycles in (0, 3, 8, True, '2', 2., None):
            with self.subTest(cycles=cycles), self.assertRaises(ValueError):
                validate(dict(base, args=dict(args, cycles=cycles)))
        for bad in (dict(base, confirmed=False), dict(base, args=dict(args, run=True)),
                    dict(base, args=dict(args, profile='15-optimized', keys='1d')),
                    dict(base, args=dict(args, keys='ws')), dict(base, args=dict(args, path='input')),
                    dict(base, args=dict(args, isolated=1)), dict(base, args=dict(args, session=''))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate(bad)

    def test_free_direction_and_first_leg_are_restricted_to_one_command(self):
        catalog = display_catalog()['free_combined']
        self.assertEqual(set(catalog['keys']), {'1w','2w','3w','4w','4s','1a','3a','4a','1d','4d'})
        base = dict(request_id=uuid.uuid4().hex, boot_id=BOOT, expected_job=None,
                    op='start', profile=catalog['id'], cycles=None, confirmed=True)
        for op in ('preflight','start'):
            candidate = dict(base, op=op, keys='1w', free_variant='15-optimized')
            if op == 'preflight':
                del candidate['confirmed']
            self.assertEqual(validate(candidate), candidate)
            for bad in (dict(candidate, keys='4s'), dict(candidate, free_variant='30-standard', keys='3a'),
                        dict(candidate, free_variant=None), dict(candidate, profile='single_four')):
                with self.assertRaises(ValueError):
                    validate(bad)
        for key in catalog['keys']:
            self.assertEqual(validate(dict(base, keys=key))['keys'], key)
        for value in (base, dict(base, keys='2w4s'), dict(base, keys='1s'), dict(base, keys='2a'),
                      dict(base, keys='4d', cycles=2), dict(base, keys='4d', confirmed=False)):
            with self.subTest(value=value), self.assertRaises(ValueError):
                validate(value)
        self.assertEqual(validate(request(mode='manual_free', step=109))['mode'], 'manual_free')
        with self.assertRaises(ValueError):
            validate(request(mode='manual_free', step=770))
