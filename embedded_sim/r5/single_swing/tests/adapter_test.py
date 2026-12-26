#!/usr/bin/env python3
# 功能与用途：在板端用合成参考核对独立随摆推进的阶段、方向、等待边界、缓存拒绝及原生检查路由。
import csv
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

if not sys.platform.startswith('linux'):
    raise RuntimeError('项目检查只在RK3588/Linux维护窗口执行')
HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE.parents[2]))
spec = importlib.util.spec_from_file_location('single_swing_adapter_test_subject', HERE/'adapter.py')
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)


def fixture_rows():
    rows, previous = [], [0.]*16

    def emit(phase, leg, qs):
        nonlocal previous
        swing = phase in ('lift', 'travel', 'lower', 'touchdown')
        for q in qs:
            dq = [(value-old)/.01 for value, old in zip(q, previous)]
            rows.append([len(rows)*.01, phase, leg]+q+dq+[0.]*16+
                        [0. if swing and index == leg else 1. for index in range(4)])
            previous = list(q)

    zero = [0.]*16
    for phase in ('startup', 'settle', 'R5_STAGE_READY'):
        emit(phase, -1, [zero]*3)
    for leg in adapter.ORDER:
        peak = adapter.LIFT_DIRECTIONS[leg]*math.radians(69.5)
        curve = []
        for sample in range(200):
            u = sample/199
            q = list(zero)
            q[4*leg+1] = peak*(u*u*u*(10+u*(-15+6*u)))
            curve.append(q)
        emit('lift', leg, curve)
        emit('travel', leg, [curve[-1]]*3)
        emit('lower', leg, list(reversed(curve)))
        for phase in ('touchdown', 'R5_STAGE_LANDING_SETTLE', 'R5_STAGE_LANDED'):
            emit(phase, leg, [zero]*3)
    emit('done', -1, [zero]*3)
    return rows


class SingleSwingAdapter(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.path = self.root/'reference.csv'
        self.rows = fixture_rows()

    def write(self):
        with self.path.open('w', newline='', encoding='utf-8') as stream:
            stream.write(f'# im6014_r4_trajectory version=R5_1 schema=1 rate_hz=100 model_sha256={adapter.MODEL_SHA}\n')
            writer = csv.writer(stream)
            writer.writerow(adapter.HEADER)
            writer.writerows(self.rows)

    def test_fixed_four_leg_reference_has_five_waiting_boundaries(self):
        self.write()
        details = adapter.csv_details(self.path)
        self.assertEqual([event['leg'] for event in details['phases'] if event['phase'] == 'lift'], [0, 3, 1, 2])
        self.assertEqual([gate['kind'] for gate in details['boundaries']],
                         ['ready_for_swing']+['landed_before_swing']*3+['complete'])
        self.assertEqual(details['lift_joint_peaks_deg'], [69.5]*4)
        self.assertFalse(details['sealed_feet_validated'])

    def test_old_push_body_phase_or_wrong_leg_order_is_rejected(self):
        self.rows[9][1] = 'body_shift'
        self.write()
        with self.assertRaisesRegex(RuntimeError, '支撑|阶段'):
            adapter.csv_details(self.path)
        self.rows = fixture_rows()
        for row in self.rows:
            if row[1] == 'lift':
                row[2] = 3
                break
        self.write()
        with self.assertRaises(RuntimeError):
            adapter.csv_details(self.path)

    def test_signed_peak_and_zero_feedforward_are_required(self):
        for corrupt in ('sign', 'feedforward'):
            self.rows = fixture_rows()
            for row in self.rows:
                if row[2] == 1 and corrupt == 'sign':
                    row[3+5] *= -1
                if row[1] == 'travel' and corrupt == 'feedforward':
                    row[3+32] = .1
            self.write()
            with self.subTest(corrupt=corrupt), self.assertRaises(RuntimeError):
                adapter.csv_details(self.path)

    def test_waiting_motion_and_resume_jump_are_rejected(self):
        for corrupt in ('velocity', 'jump'):
            self.rows = fixture_rows()
            if corrupt == 'velocity':
                self.rows[8][3+16] = .01
            else:
                self.rows[9][3] = math.radians(.2)
            self.write()
            with self.subTest(corrupt=corrupt), self.assertRaisesRegex(RuntimeError, '静止|连续'):
                adapter.csv_details(self.path)

    def test_excess_speed_or_wrong_support_is_rejected(self):
        for column, value in ((3+16, math.radians(81)), (3+48, 1.)):
            self.rows = fixture_rows()
            self.rows[10][column] = value
            self.write()
            with self.subTest(column=column), self.assertRaises(RuntimeError):
                adapter.csv_details(self.path)

    def test_profile_identity_does_not_change_original_r5_1(self):
        original = adapter.ROOT/'embedded_sim/r5/R5_1'
        before = {name: adapter.sha(original/name) for name in ('src/main.cpp', 'adapter.py', 'staged_adapter.py')}
        identity = adapter.context()
        self.assertEqual(identity['profile'], 'r5_single_swing')
        self.assertEqual(identity['motor_parameter_profile'], 'P003')
        self.assertEqual(identity['swing_lift_kp'], 30.)
        self.assertEqual(identity['motor_parameters']['swing_kp'], [20., 30., 20., 20.]*4)
        self.assertEqual(identity['motor_parameters']['torque_budget_nm'], [20.]*16)
        self.assertTrue(identity['body_advance_during_swing'])
        self.assertFalse(identity['all_support_body_advance'])
        for name, digest in before.items():
            self.assertEqual(adapter.sha(original/name), digest)
        for steps in (True, 1, 8, 4.):
            with self.subTest(steps=steps), self.assertRaises(RuntimeError):
                adapter.context(steps)

    def test_missing_cache_never_builds_or_generates_implicitly(self):
        with mock.patch.object(adapter, 'ROOT', self.root), \
                mock.patch.object(adapter, 'context', return_value=dict(steps=4, profile='r5_single_swing')), \
                mock.patch.object(adapter.subprocess, 'run') as run:
            with self.assertRaisesRegex(RuntimeError, 'prepare --swing-advance'):
                adapter.prepared()
            run.assert_not_called()

    def test_explicit_preparation_refuses_an_active_motor_service(self):
        with mock.patch.object(adapter, 'context', return_value=dict(steps=4, profile='r5_single_swing')), \
                mock.patch('controllers.r5.service.require_preparation_idle', side_effect=RuntimeError('后台仍在控制机器')), \
                mock.patch.object(adapter.subprocess, 'run') as run:
            with self.assertRaisesRegex(RuntimeError, '后台仍在控制机器'):
                adapter.prepared(generate=True)
            run.assert_not_called()

    def test_native_check_uses_readonly_cli_and_matching_boundaries(self):
        self.write()
        expected = [point['after_index'] for point in adapter.csv_details(self.path)['boundaries']]
        native = dict(profile='r5_single_swing', r5_single_swing_revision=1, boundaries=expected,
                      parameter_profile='P003', model_family='R5', model_sha256=adapter.MODEL_SHA,
                      steps=4, rows=len(self.rows))
        result = subprocess.CompletedProcess([], 0, json.dumps(native), '')
        with mock.patch.object(Path, 'is_file', return_value=True), \
                mock.patch.object(adapter.subprocess, 'run', return_value=result) as run:
            self.assertEqual(adapter.native_details(self.path), native)
        command = run.call_args.args[0]
        self.assertEqual(command[1], 'single-swing-check')
        self.assertEqual(command[command.index('--steps')+1], '4')
        self.assertEqual(command[command.index('--trajectory')+1], str(self.path))
        native['boundaries'] = expected[:-1]
        with mock.patch.object(Path, 'is_file', return_value=True), \
                mock.patch.object(adapter.subprocess, 'run', return_value=subprocess.CompletedProcess([], 0, json.dumps(native), '')):
            with self.assertRaisesRegex(RuntimeError, '等待点或样本数不一致'):
                adapter.native_details(self.path)


if __name__ == '__main__':
    unittest.main()
