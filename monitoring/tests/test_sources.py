# 功能与用途：自动化回归：检查网页监控的监控遥测读取、数据失效及展示字段，用于板端或隔离测试环境中的功能验证。
import csv
import io
import json
import tempfile
import time
import unittest
from pathlib import Path

from monitoring.sources import Sampler, safe_log_path, tail_motor


HEADER = ('t_s,joint,state,source_index,model_q_rad,q_ref_rad,feedback_nm,model_dq_rad_s,dq_ref_rad_s,'
          'kp,kd,tau_load_nm,tau_source_nm,budget_nm,driver_c,winding_c,feedback_fresh,channel_available,'
          'source_phase,stage_run,stage_gate,stage_kind,gate_reason,dt_ms,work_ms,gate_elapsed_s,gate_stable_s').split(',')


def frame(t, count=16, state='STAGE_WAIT', torque=-8.55):
    rows = []
    for j in range(1, count+1):
        row = dict.fromkeys(HEADER, 0)
        row.update(t_s=t, joint=j, state=state, source_index=1493, model_q_rad=0., q_ref_rad=.01,
                   feedback_nm=torque if j == 13 else 1., kp=60, kd=1.2, tau_load_nm=-6 if j == 13 else 0,
                   budget_nm=10, driver_c=32, winding_c=30, feedback_fresh=1, channel_available=1,
                   source_phase='R5_STAGE_BEFORE_LIFT', stage_run=1, stage_gate=6,
                   stage_kind='body_done_before_lift', gate_reason='torque_headroom', dt_ms=10.1, work_ms=4.)
        rows.append(row)
    return rows


def write_log(path, frames, partial=''):
    path.parent.mkdir(parents=True, exist_ok=True)
    data = io.StringIO(newline='')
    writer = csv.DictWriter(data, fieldnames=HEADER)
    writer.writeheader()
    writer.writerows(frames)
    path.write_bytes(data.getvalue().encode()+partial.encode())


class TelemetrySources(unittest.TestCase):
    def test_tail_uses_last_complete_frame_and_rejects_torn_trailing_cycle(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)/'log.csv'
            write_log(p, frame(1.)+frame(2., 14), '2.0,15,STAGE_')
            sample = tail_motor(p)
            self.assertEqual(sample['frame_time_s'], 1.)
            self.assertEqual(len(sample['joints']), 16)
            self.assertAlmostEqual(sample['joints'][12]['margin_nm'], 1.45)
            self.assertEqual(sample['joints'][12]['leg'], '右后')

    def test_recalculated_margin_includes_pd_demand_not_only_feedback(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)/'log.csv'
            rows = frame(1., torque=1.)
            rows[12].update(q_ref_rad=-.05, tau_load_nm=-6)
            write_log(p, rows)
            j = tail_motor(p)['joints'][12]
            self.assertEqual(j['demand_nm'], -9.)
            self.assertEqual(j['margin_nm'], 1.)

    def test_bounded_tail_skips_old_frames_and_refuses_incomplete_only_file(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)/'log.csv'
            write_log(p, [row for i in range(200) for row in frame(i)])
            self.assertEqual(tail_motor(p)['frame_time_s'], 199.)
            write_log(p, frame(1., 8))
            with self.assertRaises(ValueError):
                tail_motor(p)

    def test_log_path_cannot_escape_hardware_directory(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for value in ('../outside.csv', '/etc/passwd', 'logs/hardware/../../../outside.csv', 'runtime/R5/hardware.conf'):
                self.assertIsNone(safe_log_path(root, value))
            self.assertEqual(safe_log_path(root, 'logs/hardware/R5_2-1/run_1.csv'), (root/'logs/hardware/R5_2-1/run_1.csv').resolve())

    def test_nonfinite_newest_frame_is_not_presented_as_live_feedback(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)/'log.csv'
            bad = frame(2.)
            bad[12]['model_q_rad'] = float('nan')
            write_log(p, frame(1.)+bad)
            self.assertEqual(tail_motor(p)['frame_time_s'], 1.)

    def test_many_viewers_share_one_sampler_and_stale_pressures_are_not_fresh(self):
        with tempfile.TemporaryDirectory() as folder:
            calls = dict(motor=0, gas=0)
            def motor():
                calls['motor'] += 1
                return dict(model_family='R5', state='CURRENT_HOLD')
            def gas():
                calls['gas'] += 1
                return dict(pressures={'4': dict(valid=True, pressure_kpa=-35., sample_at=time.monotonic()-2.)})
            sampler = Sampler(Path(folder), motor, gas, lambda: dict(active=False, phase='FAULT', motor=dict(state='STAGE_BLOCKED')))
            sampler.sample()
            for _ in range(50):
                s = sampler.snapshot()
                self.assertFalse(s['gas']['pressures']['4']['fresh_now'])
                self.assertEqual(s['motor']['state'], 'CURRENT_HOLD')
                self.assertEqual(s['task']['motor']['state'], 'STAGE_BLOCKED')
            self.assertEqual(calls, dict(motor=1, gas=1))
            sampler.sample()
            self.assertEqual(calls, dict(motor=1, gas=1))
            json.dumps(sampler.snapshot(), allow_nan=False)
