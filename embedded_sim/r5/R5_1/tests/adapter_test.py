# 功能与用途：自动化回归：检查R5单足的R5_1单足有限参考、缓存与导出契约，用于板端或隔离测试环境中的功能验证。
"""Board-only contracts. Native export is opt-in; no real serial I/O or service changes."""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('r5_1_adapter', HERE/'adapter.py')
api = importlib.util.module_from_spec(spec)
spec.loader.exec_module(api)
NATIVE_BINARY = None


class AdapterContract(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name)/'gait.csv'
        phases = ['startup', 'settle', 'body_shift', 'body_settle', 'lift', 'travel', 'lower', 'touchdown', 'done']
        self.rows = []
        for tick, phase in enumerate(phases):
            airborne = phase in ('lift', 'travel', 'lower', 'touchdown')
            self.rows.append([tick*.01, phase, 0 if airborne else -1]+[0.]*48+
                             ([0, 1, 1, 1] if airborne else [1]*4))

    def tearDown(self):
        self.temp.cleanup()

    def write(self):
        with self.path.open('w', encoding='utf-8', newline='') as stream:
            stream.write(f'# im6014_r4_trajectory version=R5_1 schema=1 rate_hz=100 model_sha256={api.MODEL_SHA}\n')
            writer = csv.writer(stream)
            writer.writerow(api.HEADER)
            writer.writerows(self.rows)

    def test_actual_phase_summary_and_leg_count(self):
        self.write()
        details = api.csv_details(self.path, 1)
        self.assertEqual(details['single_leg_swings'], 1)
        self.assertEqual(details['support_boundaries'][0]['after_index'], 3)
        self.assertFalse(details['suction_integration'])
        with self.assertRaises(RuntimeError):
            api.csv_details(self.path, 4)

    def test_nonfinite_reference_and_simulation_torque_are_rejected(self):
        for column, value in ((3, float('nan')), (19, float('inf')), (35, .5)):
            prior = self.rows[4][column]
            self.rows[4][column] = value
            self.write()
            with self.assertRaises(RuntimeError):
                api.csv_details(self.path, 1)
            self.rows[4][column] = prior

    def test_unverified_support_or_moving_gate_is_rejected(self):
        for row, column, value in ((4, 51, 1), (3, 19, .1), (4, 3, .1)):
            prior = self.rows[row][column]
            self.rows[row][column] = value
            self.write()
            with self.assertRaises(RuntimeError):
                api.csv_details(self.path, 1)
            self.rows[row][column] = prior

    def test_time_gaps_wrong_leg_and_missing_landing_are_rejected(self):
        for row, column, value in ((4, 0, .045), (4, 2, 3), (7, 1, 'lower')):
            prior = self.rows[row][column]
            self.rows[row][column] = value
            self.write()
            with self.assertRaises(RuntimeError):
                api.csv_details(self.path, 1)
            self.rows[row][column] = prior

    def test_runtime_never_generates_missing_cache(self):
        with patch.object(api, 'ROOT', Path(self.temp.name)), patch.object(api.subprocess, 'run') as execute:
            with self.assertRaisesRegex(RuntimeError, '未发送运动请求'):
                api.prepared('forward', 4, generate=False)
            execute.assert_not_called()

    def test_invalid_count_or_backward_never_launches_exporter(self):
        with patch.object(api.subprocess, 'run') as execute:
            for value in (0, -1, True, 1.5, 1000001):
                with self.assertRaises(RuntimeError):
                    api.prepared('forward', value, generate=True)
            with self.assertRaises(RuntimeError):
                api.prepared('backward', 4, generate=True)
            execute.assert_not_called()


class ClientContract(unittest.TestCase):
    def setUp(self):
        root = HERE.parents[2]
        spec = importlib.util.spec_from_file_location('r5_single_leg_client', root/'controllers/r5/service.py')
        self.client = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.client)
        self.client.initialize = Mock()
        self.client.status = Mock(return_value=dict(model_family='R5', model_sha256=self.client.MODEL_SHA,
            config=str(self.client.CONFIG), support_control_revision=8, runtime_fault_hold_supported=True,
            ready=True, supported_gaits=['R5_1', 'R5_2', 'R5_2-1']))
        self.client.call = Mock(return_value='OK accepted')
        self.planner = Mock()
        self.planner.prepared.return_value = Path('/tmp/prepared.csv')
        self.client.adapter = Mock(return_value=self.planner)

    def test_single_leg_steps_and_old_diagonal_counts(self):
        for selector, arguments, expected in (
                ('R5_1', ['run'], 4), ('R5_1', ['run', '--steps', '1'], 1),
                ('R5_1', ['left'], 4), ('R5_2', ['run'], 2), ('R5_2-1', ['left'], 1)):
            self.client.main(['--selector', selector, *arguments, '--no-watch'])
            self.assertEqual(self.planner.prepared.call_args.args[1], expected)
            self.assertIn(f'run-gait {selector} {expected} ', self.client.call.call_args.args[0])

    def test_single_leg_cycles_backward_and_unsupported_backend_are_rejected(self):
        for arguments in (['run', '--cycles', '4'], ['back'], ['run', '--steps', '0']):
            with self.assertRaises(RuntimeError):
                self.client.main(['--selector', 'R5_1', *arguments, '--no-watch'])
        self.client.status.return_value['supported_gaits'] = ['R5_2', 'R5_2-1']
        with self.assertRaises(RuntimeError):
            self.client.main(['--selector', 'R5_1', 'run', '--no-watch'])
        self.client.call.assert_not_called()


class NativeExportTest(unittest.TestCase):
    def test_actual_one_leg_export_passes_shared_support_boundary_contract(self):
        if not NATIVE_BINARY:
            self.skipTest('Run explicitly on the drive board with --binary')
        identity = json.loads(subprocess.run([NATIVE_BINARY, '--export-identity'], check=True,
                                            capture_output=True, text=True).stdout)
        self.assertEqual(identity['source_sha256'], api.source_identity())
        self.assertEqual(identity['model_sha256'], api.MODEL_SHA)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'gait.csv'
            subprocess.run([NATIVE_BINARY, '--headless', '--check-gait', '--cycles', '1',
                            '--hardware-trajectory', str(path)], check=True)
            details = api.csv_details(path, 1)
            self.assertEqual(details['single_leg_swings'], 1)
            self.assertEqual(len(details['support_boundaries']), 1)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--binary')
    options, rest = parser.parse_known_args()
    NATIVE_BINARY = options.binary
    unittest.main(argv=[sys.argv[0], *rest])
