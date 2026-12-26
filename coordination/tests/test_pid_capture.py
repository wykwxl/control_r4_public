import csv
import io
import json
from pathlib import Path
import tempfile
import unittest
import uuid
import zipfile

from coordination.pid_capture import (
    PID_BASELINE, PID_DEFAULT_VARIANT, PID_FRONT_BIAS_VARIANT, PID_J2_BIAS_VARIANT, PID_J6_BIAS_VARIANT, PID_KP_VARIANT,
    PID_THREE_LEG_VARIANT, PID_LOG_DIR, export_capture, require_native_logging, require_pid_trial_motor,
)


class PidCapture(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.log_dir = self.root/PID_LOG_DIR
        self.log_dir.mkdir(parents=True)
        self.job_id = uuid.uuid4().hex
        self.journal = self.log_dir/f'20261210_090000_{self.job_id}.jsonl'
        self.native_log = self.root/'motor.csv'
        anchor = dict(motor_session='fixture-session', motor_run=9)
        motor = dict(stage_session='fixture-session', stage_run=9, log=self.native_log.name,
                     control_sample=dict(t_s=1.04, stage_run=9), async_csv=dict(error='none'))
        self.state = dict(job=self.job_id, pid_trial=True, active=False, phase='COMPLETE', anchor=anchor,
                          motor=motor, motor_log=self.native_log.name, trajectory_sha256='reference-sha',
                          motor_config_file_sha256='configuration-sha', lift_joint_peaks_deg=[69.5]*4)

    def write_journal(self):
        self.journal.write_text(json.dumps(self.state)+'\n', encoding='utf-8')

    def test_export_keeps_complete_frames_within_the_observed_run(self):
        self.write_journal()
        header = ['t_s', 'stage_run', 'joint', 'gait', 'kp', 'predicted_nm']
        with self.native_log.open('w', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(header)
            for stamp, run, count in ((1.01, 8, 16), (1.02, 9, 16), (1.03, 9, 15),
                                      (1.04, 9, 16), (1.05, 9, 16), (1.06, 10, 16)):
                writer.writerows((stamp, run, joint, 'R5_1', 25, 2) for joint in range(1, count+1))
        path = export_capture(self.root, self.log_dir, self.job_id)
        self.assertEqual(path, self.journal.with_suffix('.zip'))
        with zipfile.ZipFile(path) as archive:
            summary = json.loads(archive.read('capture.json'))
            rows = list(csv.DictReader(io.StringIO(archive.read('motor.csv').decode('utf-8'))))
            self.assertEqual(archive.read('task.jsonl'), self.journal.read_bytes())
        self.assertEqual(summary['frame_count'], 2)
        self.assertEqual(summary['incomplete_frames'], 1)
        self.assertEqual(summary['motor_config_file_sha256'], 'configuration-sha')
        self.assertEqual(summary['pid_variant'], PID_BASELINE)
        self.assertEqual(len(rows), 32)
        self.assertEqual({(row['t_s'], row['stage_run']) for row in rows}, {('1.02', '9'), ('1.04', '9')})

    def test_export_requires_a_finished_task_with_a_matching_session(self):
        self.state['active'] = True
        self.write_journal()
        with self.assertRaisesRegex(ValueError, '任务结束|采集结束'):
            export_capture(self.root, self.log_dir)
        self.state.update(active=False, phase='FAULT')
        self.state['motor']['stage_session'] = 'unrelated-session'
        self.write_journal()
        with self.assertRaisesRegex(ValueError, '可确认'):
            export_capture(self.root, self.log_dir)
        self.assertFalse(self.journal.with_suffix('.zip').exists())

    def test_preflight_rejects_a_disabled_native_log(self):
        require_native_logging(self.state['motor'])
        self.state['motor']['async_csv']['error'] = 'csv_write_failed'
        with self.assertRaisesRegex(RuntimeError, '100Hz日志未就绪'):
            require_native_logging(self.state['motor'])

    def test_left_front_variant_requires_j2_support_and_p002_gains(self):
        motor = dict(self.state['motor'], r5_pid70_trial_revision=1, r5_pid70_trial_config_ready=True)
        with self.assertRaisesRegex(RuntimeError, '缺少70° J2试验支持'):
            require_pid_trial_motor(motor, PID_J2_BIAS_VARIANT)
        motor['r5_pid70_trial_revision'] = 2
        with self.assertRaisesRegex(RuntimeError, 'J2摆动Kp25/Kd0.4'):
            require_pid_trial_motor(motor, PID_J2_BIAS_VARIANT)
        motor['r5_pid70_j2_trial_config_ready'] = True
        require_pid_trial_motor(motor, PID_J2_BIAS_VARIANT)

    def test_front_variant_requires_combined_support_and_both_joint_gains(self):
        motor = dict(self.state['motor'], r5_pid70_trial_revision=2,
                     r5_pid70_j2_trial_config_ready=True, r5_pid70_trial_config_ready=True)
        with self.assertRaisesRegex(RuntimeError, '缺少70° J2/J6试验支持'):
            require_pid_trial_motor(motor, PID_FRONT_BIAS_VARIANT)
        motor['r5_pid70_trial_revision'] = 3
        with self.assertRaisesRegex(RuntimeError, 'J2/J6摆动Kp25/Kd0.4'):
            require_pid_trial_motor(motor, PID_FRONT_BIAS_VARIANT)
        motor['r5_pid70_front_trial_config_ready'] = True
        require_pid_trial_motor(motor, PID_FRONT_BIAS_VARIANT)

    def test_original_three_leg_variant_requires_revision_four_and_all_selected_gains(self):
        motor = dict(self.state['motor'], r5_pid70_trial_revision=3,
                     r5_pid70_j2_trial_config_ready=True, r5_pid70_trial_config_ready=True,
                     r5_pid70_front_trial_config_ready=True)
        with self.assertRaisesRegex(RuntimeError, '缺少70° J2/J6/J14试验支持'):
            require_pid_trial_motor(motor, PID_THREE_LEG_VARIANT)
        motor['r5_pid70_trial_revision'] = 4
        with self.assertRaisesRegex(RuntimeError, 'J2/J6/J14摆动Kp25/Kd0.4'):
            require_pid_trial_motor(motor, PID_THREE_LEG_VARIANT)
        motor['r5_pid70_three_leg_trial_config_ready'] = True
        require_pid_trial_motor(motor, PID_THREE_LEG_VARIANT)

    def test_all35_default_requires_revision_five_and_its_own_capability(self):
        motor = dict(self.state['motor'], r5_pid70_trial_revision=4,
                     r5_pid70_three_leg_trial_config_ready=True)
        with self.assertRaisesRegex(RuntimeError, '缺少70° .*35%'):
            require_pid_trial_motor(motor, PID_DEFAULT_VARIANT)
        motor['r5_pid70_trial_revision'] = 5
        with self.assertRaisesRegex(RuntimeError, 'Kp25/Kd0.4'):
            require_pid_trial_motor(motor, PID_DEFAULT_VARIANT)
        motor['r5_pid70_three_leg_35_trial_config_ready'] = True
        require_pid_trial_motor(motor, PID_DEFAULT_VARIANT)

    def test_j6_variants_require_the_native_trial_and_p002_j6_gains(self):
        motor = self.state['motor']
        require_pid_trial_motor(motor, PID_BASELINE)
        for variant in (PID_J6_BIAS_VARIANT, PID_KP_VARIANT):
            with self.subTest(variant=variant):
                with self.assertRaisesRegex(RuntimeError, '缺少70° J6试验支持'):
                    require_pid_trial_motor(motor, variant)
                with self.assertRaisesRegex(RuntimeError, 'Kp25/Kd0.4'):
                    require_pid_trial_motor(dict(motor, r5_pid70_trial_revision=1), variant)
                require_pid_trial_motor(dict(motor, r5_pid70_trial_revision=1, r5_pid70_trial_config_ready=True), variant)

    def test_export_rejects_a_mismatched_native_variant(self):
        self.state['pid_variant'] = PID_DEFAULT_VARIANT
        self.state['motor']['stage_pid70_trial'] = PID_KP_VARIANT
        self.write_journal()
        with self.assertRaisesRegex(ValueError, '可确认'):
            export_capture(self.root, self.log_dir)
