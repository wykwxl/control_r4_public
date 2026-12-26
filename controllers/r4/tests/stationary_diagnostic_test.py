# 功能与用途：自动化回归：检查控制器的零位J2隔离参考、缓存与共享预算，用于板端或隔离测试环境中的功能验证。
"""Stationary isolation, prepared cache and shared-budget contracts; no motors."""
import contextlib
import csv
import importlib.util
import io
import itertools
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[3]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


diag = load('stationary', ROOT/'diagnostics/r4_stationary_diagnostic.py')


def decode(payload):
    stream = io.StringIO(payload.decode());identity = stream.readline()
    reader = csv.DictReader(stream)
    return identity, reader.fieldnames, list(reader)


class StationaryTest(unittest.TestCase):
    def stage(self):
        folder = tempfile.TemporaryDirectory(prefix='stationary-');self.addCleanup(folder.cleanup)
        root = Path(folder.name)
        for name in ('runtime/R4_1/hardware.conf', 'embedded_sim/r4/versions.json',
                     'embedded_sim/r4/models/climb_robot_r4_torque20.xml',
                     'trajectories/R4_1/gait.csv', 'trajectories/R4_2/gait.csv',
                     'trajectories/R4_2/gait.csv.manifest.json'):
            target = root/name;target.parent.mkdir(parents=True, exist_ok=True);shutil.copyfile(ROOT/name, target)
        return root

    def api(self, root):
        state = dict(shared_r4_backend=True, support_control_revision=1, supported_gaits=['R4_1', 'R4_2'], ready=True,
                     state='WAIT', home_verified=True, config=str(root/'runtime/R4_1/hardware.conf'), target_deg=[0.]*16)
        return Mock(status=Mock(return_value=state), call=Mock(return_value='OK accepted'))

    def test_all_twenty_cases_freeze_other_axes_return_home_and_hold_with_zero_velocity(self):
        for gait in ('R4_1', 'R4_2'):
            for n in (1, 2):
                for legs in itertools.combinations(diag.LEGS, n):
                    with self.subTest(gait=gait, legs=legs):
                        payload, info = diag.make_plan(ROOT, gait, legs)
                        identity, fields, rows = decode(payload)
                        self.assertIn('version='+gait+' schema=1 rate_hz=100', identity)
                        self.assertEqual(len(fields), 55);self.assertEqual(len(rows), 901)
                        selected = {4*diag.LEGS.index(l)+1 for l in legs}
                        held = [r for r in rows if r['phase'] == 'DIAG_PEAK_HOLD']
                        self.assertAlmostEqual(float(held[-1]['t_s'])-float(held[0]['t_s']), 3.)
                        for index, row in enumerate(rows):
                            self.assertAlmostEqual(float(row['t_s']), index*.01)
                            q = [float(row[k]) for k in fields[3:19]]
                            dq = [float(row[k]) for k in fields[19:35]]
                            self.assertTrue(all(math.isfinite(v) for v in q+dq))
                            self.assertEqual([q[j] for j in range(16) if j not in selected], [0.]*(16-n))
                            self.assertEqual([dq[j] for j in range(16) if j not in selected], [0.]*(16-n))
                            self.assertEqual([float(row[k]) for k in fields[35:51]], [0.]*16)
                            if row in held:
                                self.assertEqual(dq, [0.]*16)
                                self.assertEqual([float(row[k]) for k in fields[51:]], [0. if l in legs else 1. for l in diag.LEGS])
                            self.assertTrue(all(abs(math.degrees(v)) <= 48 for v in dq))
                        for row in (rows[0], rows[-1]):
                            self.assertEqual([float(row[k]) for k in fields[3:51]], [0.]*48)
                        self.assertFalse(info['world_body_pose_locked'])
                        for j in selected:
                            self.assertAlmostEqual(float(held[0][fields[3+j]]), math.radians(info['target_deg'][j]), places=10)
                            self.assertTrue(49 < abs(info['target_deg'][j]) < 51 if gait == 'R4_1' else
                                            abs(abs(info['target_deg'][j])-35) < .00001)

    def test_analytic_velocity_matches_position_curve(self):
        payload, _ = diag.make_plan(ROOT, 'R4_1', ('front_left',))
        _, fields, rows = decode(payload)
        for a, b, c in zip(rows, rows[1:], rows[2:]):
            numerical = (float(c[fields[4]])-float(a[fields[4]]))/.02
            self.assertLess(abs(numerical-float(b[fields[20]])), .0002)

    def test_aliases_pairs_and_invalid_selections(self):
        self.assertEqual(diag.select_legs(['RR', 'FL']), ('front_left', 'rear_right'))
        for names in ([], ['FL', 'front_left'], ['FL', 'FR', 'RR'], ['XX']):
            with self.assertRaises(RuntimeError):diag.select_legs(names)

    def test_invalid_timing(self):
        for rise, hold in ((0, 3), (1.99, 3), (math.nan, 3), (2, math.inf), (2, 0), (2.001, 3), (2, 31)):
            with self.assertRaises(RuntimeError):diag.make_plan(ROOT, 'R4_1', ('rear_right',), rise, hold)

    def test_prepare_is_idempotent_run_needs_matching_cache_and_tampering_is_rejected(self):
        root = self.stage();legs = ('rear_right',)
        with self.assertRaisesRegex(RuntimeError, '缺少'):diag.prepared(root, 'R4_1', legs)
        path, meta = diag.prepared(root, 'R4_1', legs, generate=True)
        before = path.stat().st_mtime_ns
        with patch.object(diag, 'make_plan', side_effect=AssertionError('runtime must not generate curves')), patch.object(diag, 'source', side_effect=AssertionError('runtime must not parse source CSV')):
            self.assertEqual(diag.prepared(root, 'R4_1', legs), (path, meta))
        self.assertEqual(path.stat().st_mtime_ns, before)
        path.write_bytes(path.read_bytes()+b'\n')
        with self.assertRaisesRegex(RuntimeError, '哈希不符'):diag.prepared(root, 'R4_1', legs, generate=True)

    def test_config_change_invalidates_cache_without_overwriting_it(self):
        root = self.stage();legs = ('front_left', 'rear_right')
        path, _ = diag.prepared(root, 'R4_2', legs, generate=True);prior = path.read_bytes()
        config = root/'runtime/R4_1/hardware.conf';config.write_bytes(config.read_bytes()+b'\n# changed\n')
        with self.assertRaisesRegex(RuntimeError, '缺少'):diag.prepared(root, 'R4_2', legs)
        self.assertEqual(path.read_bytes(), prior)

    def test_source_tamper_and_hardware_limit_violation_are_rejected(self):
        root = self.stage();path = root/'trajectories/R4_1/gait.csv';original = path.read_bytes()
        path.write_bytes(original+b'\n')
        with self.assertRaisesRegex(RuntimeError, '登记'):diag.make_plan(root, 'R4_1', ('rear_right',))
        path.write_bytes(original)
        config = root/'runtime/R4_1/hardware.conf'
        text = config.read_text();text = '\n'.join('upper_deg='+','.join(['1']*16) if l.startswith('upper_deg=') else l for l in text.splitlines())
        config.write_text(text.replace('joint_angle_limits_enabled=false','joint_angle_limits_enabled=true'))
        with self.assertRaisesRegex(RuntimeError, '限位'):diag.make_plan(root, 'R4_1', ('rear_left',))

    def test_submit_selects_gait_in_same_backend_with_no_start_stop_or_build(self):
        root = self.stage();api = self.api(root);path = root/'short.csv'
        with contextlib.redirect_stdout(io.StringIO()):diag.submit(api, root, 'R4_2', path)
        api.call.assert_called_once_with(f'run-gait R4_2 0 {path}')

    def test_submit_rejects_unhomed_moving_wrong_backend_config_and_bad_home_targets(self):
        root = self.stage()
        for changes in (dict(state='MOTION_HOLD'), dict(ready=False), dict(home_verified=False),
                        dict(shared_r4_backend=False), dict(supported_gaits=['R4_1']),
                        dict(config=str(root/'other.conf')), dict(target_deg=[0.]*15), dict(target_deg=[math.nan]*16),
                        dict(target_deg=[1.]*16)):
            api = self.api(root);api.status.return_value.update(changes)
            with self.assertRaises(RuntimeError):diag.submit(api, root, 'R4_2', root/'short.csv')
            api.call.assert_not_called()

    def test_prepare_all_sends_no_ipc_and_run_never_generates_missing_cache(self):
        root = self.stage()
        with patch.object(diag, 'ROOT', root), patch.object(diag, 'client') as api, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(diag.main(['prepare', '--all']), 0)
            self.assertEqual(len(list((root/'runtime').rglob('stationary_*.csv'))), 20);api.assert_not_called()
            with self.assertRaisesRegex(RuntimeError, '缺少'):
                diag.main(['run', '--gait', 'R4_2', '--legs', 'RR', '--peak-hold', '4'])
            api.assert_not_called()


class BudgetTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory();self.addCleanup(self.folder.cleanup)
        self.api = load('budget_client', ROOT/'controllers/r4/service.py')
        self.api.CONFIG = Path(self.folder.name)/'hardware.conf'
        self.api.status = Mock(side_effect=FileNotFoundError())
        self.prior = b'# keep exact bytes\r\nzero_rad=1,2,3\r\n' + b'torque_budget_nm=10,10\r\n' + b'stance_kp=30,60\r\n'
        self.api.CONFIG.write_bytes(self.prior)

    def test_budget_patch_preserves_other_bytes_backs_up_and_is_idempotent(self):
        with contextlib.redirect_stdout(io.StringIO()):self.api.torque_budget(['--nm', '20'])
        after = self.api.CONFIG.read_bytes()
        self.assertEqual(after, self.prior.replace(b'torque_budget_nm=10,10', b'torque_budget_nm='+b','.join([b'20']*16)))
        backups = list(self.api.CONFIG.parent.glob('config_backups/*'));self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_bytes(), self.prior)
        with contextlib.redirect_stdout(io.StringIO()):self.api.torque_budget(['--nm', '20'])
        self.assertEqual(len(list(self.api.CONFIG.parent.glob('config_backups/*'))), 1)
        with contextlib.redirect_stdout(io.StringIO()):self.api.torque_budget(['--nm', '10'])
        self.assertIn(b'torque_budget_nm='+b','.join([b'10']*16), self.api.CONFIG.read_bytes())

    def test_active_controller_blocks_edit_and_budget_above_20_is_not_exposed(self):
        self.api.status = Mock(return_value=dict(state='WAIT'))
        with self.assertRaisesRegex(RuntimeError, '后台运行'):self.api.torque_budget(['--nm', '20'])
        self.assertEqual(self.api.CONFIG.read_bytes(), self.prior)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):self.api.torque_budget(['--nm', '100'])
        self.assertFalse((self.api.CONFIG.parent/'config_backups').exists())

    def test_duplicate_budget_line_rejected(self):
        self.api.CONFIG.write_bytes(self.prior+b'torque_budget_nm=10\r\n')
        with self.assertRaisesRegex(RuntimeError, '一行'):self.api.torque_budget(['--nm', '20'])
        self.assertEqual(self.api.CONFIG.read_bytes(), self.prior+b'torque_budget_nm=10\r\n')

    def test_status_distinguishes_stationary_diagnostic_from_r4_2_forward(self):
        state = dict(version='R4_2', state='CSV', phase='DIAG_PEAK_HOLD', index=300, samples=901,
                     error_deg=0., work_ms=1., dt_ms=10., progress_scale=1.,
                     trajectory_path='runtime/R4_2/diagnostics/stationary_FL_RR_test.csv',
                     q_deg=[0.]*16, target_deg=[0.]*16, torque_nm=[0.]*16, load_nm=[0.]*16)
        with contextlib.redirect_stdout(io.StringIO()) as output:self.api.show(state)
        self.assertIn('原地抬腿诊断', output.getvalue());self.assertNotIn('方向=前进', output.getvalue())

    def test_unified_service_entry_passes_diagnostic_arguments_without_compiling(self):
        self.api.SELECTOR = 'R4'
        args = ['service.py', 'diag', 'run', '--gait', 'R4_2', '--legs', 'FL', 'RR']
        with patch.object(sys, 'argv', args), patch.object(self.api.os, 'execv', side_effect=RuntimeError('exec captured')) as execute, patch.object(self.api, 'build') as build:
            with self.assertRaisesRegex(RuntimeError, 'exec captured'):self.api.main()
        execute.assert_called_once_with(sys.executable, [sys.executable, str(ROOT/'diagnostics/r4_stationary_diagnostic.py'), *args[2:]])
        build.assert_not_called()


if __name__ == '__main__':
    unittest.main()
