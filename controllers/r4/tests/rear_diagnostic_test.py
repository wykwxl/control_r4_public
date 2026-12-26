# 功能与用途：自动化回归：检查控制器的后腿参考提取、回放和IPC准入，用于板端或隔离测试环境中的功能验证。
"""Isolated rear references and IPC guards; no real serial devices."""
import csv
import importlib.util
import io
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('rear_diagnostic', ROOT/'diagnostics/r4_rear_diagnostic.py')
diag = importlib.util.module_from_spec(spec)
spec.loader.exec_module(diag)


def decode(payload):
    stream = io.StringIO(payload.decode())
    identity = stream.readline()
    reader = csv.DictReader(stream)
    return identity, reader.fieldnames, list(reader)


class RearDiagnosticTest(unittest.TestCase):
    def test_all_four_cases_preserve_envelope_and_freeze_other_axes(self):
        for leg in diag.LEGS[2:]:
            for speed in (.5, 1.):
                with self.subTest(leg=leg, speed=speed):
                    payload, info = diag.make_plan(ROOT, leg, speed)
                    identity, fields, rows = decode(payload)
                    self.assertIn('version=R4_1 schema=1 rate_hz=100', identity)
                    self.assertEqual(len(fields), 55)
                    selected = set(range(4*diag.LEGS.index(leg), 4*diag.LEGS.index(leg)+4))
                    self.assertEqual(info['rows'], len(rows))
                    self.assertEqual(rows[-1]['phase'], 'done')
                    self.assertEqual([float(rows[0][k]) for k in fields[19:35]], [0.]*16)
                    self.assertEqual([float(rows[-1][k]) for k in fields[19:35]], [0.]*16)
                    lifts = [r['swing_leg'] for i, r in enumerate(rows)
                             if r['phase'] == 'lift' and rows[i-1]['phase'] != 'lift']
                    self.assertEqual(lifts, [str(diag.LEGS.index(leg))])
                    _, _, source, _ = diag.read_source(ROOT)
                    begin, end = info['source_interval_s']
                    clip = [r for r in source if begin-1e-6 <= float(r['t_s']) <= end+1e-6]
                    for j, key in enumerate(fields[3:19]):
                        q = [float(r[key]) for r in rows]
                        dq = [float(r[fields[19+j]]) for r in rows]
                        if j not in selected:
                            self.assertEqual(len(set(q)), 1)
                            self.assertEqual(set(dq), {0.})
                            self.assertEqual({float(r[fields[51+j//4]]) for r in rows}, {1.})
                        else:
                            original = [float(r[key]) for r in clip]
                            self.assertGreaterEqual(min(q), min(original)-1e-10)
                            self.assertLessEqual(max(q), max(original)+1e-10)
                            self.assertAlmostEqual(q[0], original[0], places=10)
                            self.assertAlmostEqual(q[-1], original[-1], places=10)
                            self.assertLessEqual(max(map(abs, dq)), math.radians(100)*speed+1e-7)
                        for a, b, value in zip(q, q[1:], dq[1:]):
                            self.assertAlmostEqual((b-a)/.01, value, places=7)
                    self.assertTrue(all(abs(float(b['t_s'])-float(a['t_s'])-.01)<1e-6 for a,b in zip(rows,rows[1:])))
                    self.assertTrue(all(float(r[k]) == 0 for r in rows for k in fields[35:51]))

    def test_time_ramp_is_monotonic_and_does_not_exceed_requested_speed(self):
        for speed in (.5, 1.):
            duration = 1.33
            total = math.ceil((duration/speed+diag.RAMP)/.01)*.01
            clocks = [diag.source_clock(i*.001, duration, total) for i in range(round(total*1000)+1)]
            self.assertAlmostEqual(clocks[0], 0)
            self.assertAlmostEqual(clocks[-1], duration)
            self.assertTrue(all(0 <= b-a <= speed*.001+1e-10 for a,b in zip(clocks,clocks[1:])))
            self.assertLess(clocks[1]-clocks[0], 1e-9)
            self.assertLess(clocks[-1]-clocks[-2], 1e-9)

    def test_invalid_leg_speed_or_source_identity_never_submits(self):
        for leg, speed in [('front_left', .5), ('rear_left', 2.), ('rear_right', 0.)]:
            with self.assertRaises(RuntimeError):diag.make_plan(ROOT, leg, speed)
        with patch.object(diag, 'digest', return_value='wrong'):
            with self.assertRaisesRegex(RuntimeError, 'CSV与登记'):diag.make_plan(ROOT, 'rear_left', .5)

    def api(self):
        api = Mock()
        api.ROOT = ROOT
        api.CONFIG = ROOT/'runtime/R4_1/hardware.conf'
        api.status.return_value = dict(shared_r4_backend=True, support_control_revision=1, supported_gaits=['R4_1','R4_2'],
                                      ready=True, state='WAIT', config=str(api.CONFIG), log='virtual.csv')
        api.call.return_value = 'OK accepted'
        return api

    def test_reuses_one_backend_with_one_leg_event(self):
        api = self.api()
        path = ROOT/'runtime/R4_1/diagnostics/test.csv'
        reply, before = diag.submit(api, path)
        self.assertEqual(reply, 'OK accepted')
        api.call.assert_called_once_with(f'run-gait R4_1 1 {path}')
        self.assertEqual(before['state'], 'WAIT')

    def test_busy_legacy_other_config_and_long_path_do_not_send_commands(self):
        for change in [dict(ready=False, state='CSV'), dict(shared_r4_backend=False),
                       dict(config='/other_project/hardware.conf')]:
            api = self.api();api.status.return_value.update(change)
            with self.assertRaises(RuntimeError):diag.submit(api, ROOT/'test.csv')
            api.call.assert_not_called()
        api = self.api()
        with self.assertRaises(RuntimeError):diag.submit(api, Path('/'+'x'*260))
        api.call.assert_not_called()

    def test_cache_is_deterministic_and_tamper_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'cache.csv'
            diag.atomic_save(path, b'valid\n');diag.atomic_save(path, b'valid\n')
            with self.assertRaises(RuntimeError):diag.atomic_save(path, b'changed\n')
            self.assertEqual(path.read_bytes(), b'valid\n')

    def test_peak_hold_keeps_original_angle_and_swing_support_for_two_seconds(self):
        for leg in diag.LEGS[2:]:
            payload, info = diag.make_plan(ROOT, leg, .5, 2.)
            _, fields, rows = decode(payload)
            held = [r for r in rows if r['phase'] == 'peak_hold']
            self.assertEqual(len(held), 200)
            self.assertEqual(info['rows'], 767)
            self.assertAlmostEqual(info['duration_s'], 7.66)
            self.assertEqual(info['peak_hold_s'], 2.)
            for key in fields[3:19]:self.assertEqual(len({r[key] for r in held}), 1)
            self.assertTrue(all(abs(float(r[k])) < 1e-8 for r in held for k in fields[19:35]))
            self.assertTrue(all(float(r[leg+'_support']) == 0 for r in held))
            self.assertEqual([r['swing_leg'] for i,r in enumerate(rows)
                              if r['phase']=='lift' and rows[i-1]['phase']!='lift'], [str(diag.LEGS.index(leg))])
            j2=4*diag.LEGS.index(leg)+1
            self.assertAlmostEqual(abs(float(held[0][fields[3+j2]])),
                                   max(abs(float(r[fields[3+j2]])) for r in rows), places=9)

    def test_peak_hold_rejects_unbounded_times(self):
        for seconds in (-1., 1., 100., float('nan')):
            with self.assertRaises(RuntimeError):diag.make_plan(ROOT, 'rear_right', .5, seconds)


if __name__ == '__main__':
    unittest.main()
