# 功能与用途：自动化回归：检查控制器的离线遥测统计与报告，用于板端或隔离测试环境中的功能验证。
"""Synthetic telemetry only; these tests do not import the hardware client."""
import csv
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('support_report', ROOT/'diagnostics/r4_support_report.py')
reporter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reporter)


class ReportTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)/'run.csv'

    def write(self, mode='quiet'):
        fields = ['t_s', 'joint', 'model_q_rad', 'q_ref_rad', 'model_dq_rad_s', 'dq_ref_rad_s',
                  'planned_support', 'predicted_nm', 'feedback_nm', 'tau_load_nm', 'state', 'phase',
                  'budget_nm', 'support_gate', 'support_gate_count', 'gate_kind', 'gate_elapsed_s',
                  'gate_stable_s', 'gate_reason', 'source_index', 'gait']
        with self.path.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            for n in range(301):
                t = n*.01
                for j in range(16):
                    error = 1. if mode == 'persistent' and j == 0 else .6*math.sin(8*math.pi*t) if mode == 'oscillation' and j == 0 else 0.
                    moving = mode == 'planned_motion' and j == 0
                    ref = t*math.pi/180 if moving else 0.
                    gate = mode == 'repeated_gates' and (20 <= n < 40 or 80 <= n < 100)
                    writer.writerow(dict(t_s=t, joint=j+1, model_q_rad=ref-error*math.pi/180, q_ref_rad=ref,
                                         model_dq_rad_s=math.pi/180 if moving else 0., dq_ref_rad_s=math.pi/180 if moving else 0.,
                                         planned_support=1, predicted_nm=1, feedback_nm=1, tau_load_nm=1,
                                         state='SUPPORT_WAIT' if gate else 'WAIT', phase='hold', budget_nm=10,
                                         support_gate=int(gate), support_gate_count=1, gate_kind='before_lift',
                                         gate_elapsed_s=.2 if gate else 0, gate_stable_s=.1, gate_reason='stable_dwell',
                                         source_index=10, gait='R4_1'))

    def test_distinguishes_persistent_error_from_quiet_feedback(self):
        self.write('persistent')
        report = reporter.analyze(self.path)
        self.assertIn('persistent_joint_error', report['joints'][0]['candidates'])
        self.assertNotIn('persistent_joint_error', report['joints'][1]['candidates'])
        self.assertFalse(report['body_motion']['observable_from_motor_csv'])

    def test_oscillation_uses_error_and_requires_hysteretic_crossings(self):
        self.write('oscillation')
        report = reporter.analyze(self.path)
        self.assertIn('oscillatory_error', report['joints'][0]['candidates'])
        self.assertNotIn('oscillatory_error', report['joints'][1]['candidates'])

    def test_motor_feedback_alone_never_claims_external_motion(self):
        self.write()
        self.assertEqual(reporter.analyze(self.path)['body_motion']['assessment'],
                         'not_observable_without_external_measurement')
        self.assertEqual(reporter.analyze(self.path, observed_motion=True)['body_motion']['assessment'],
                         'external_motion_with_small_encoder_error_candidate')
        self.write('planned_motion')
        self.assertNotEqual(reporter.analyze(self.path, observed_motion=True)['body_motion']['assessment'],
                            'external_motion_with_small_encoder_error_candidate')

    def test_repeated_runs_do_not_merge_identically_numbered_gates(self):
        self.write('repeated_gates')
        self.assertEqual(len(reporter.analyze(self.path)['support_gates']), 2)


if __name__ == '__main__':
    unittest.main()
