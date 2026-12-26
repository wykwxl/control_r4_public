# 功能与用途：自动化回归：检查R5双足的双足独立规划导出、缓存身份和分组契约，用于板端或隔离测试环境中的功能验证。
"""Board-only tests; do not execute on the affected Windows workstation."""
import argparse
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('biped_adapter_contract', HERE/'staged_adapter.py')
api = importlib.util.module_from_spec(spec)
spec.loader.exec_module(api)
BINARY = None


class AdapterContract(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name)/'stages.csv'
        self.rows = []
        for index in range(1700):
            phase = 'R5_BIPED_HOME_REFERENCE'
            load = [1, 1, 1, 1]
            if index >= 300:
                local = (index-300) % 350
                a = ((index-300)//350) % 2 == 0
                phases = (('R5_BIPED_A_LIFT', 'R5_BIPED_A_ADVANCE_AND_B_SUPPORT_PUSH', 'R5_BIPED_A_LOWER', 'R5_BIPED_A_CONTACT_HOLD')
                          if a else ('R5_BIPED_B_LIFT', 'R5_BIPED_B_ADVANCE_AND_A_SUPPORT_PUSH', 'R5_BIPED_B_LOWER', 'R5_BIPED_FINAL_HOLD'))
                phase = phases[0 if local < 103 else 1 if local < 168 else 2 if local < 335 else 3]
                if local < 335:
                    load = [0, 1, 1, 0] if a else [1, 0, 0, 1]
            self.rows.append([index*.01, phase, -1]+[0]*48+load)

    def write(self):
        with self.path.open('w', encoding='utf-8', newline='') as stream:
            stream.write(f'# im6014_r4_trajectory version=R5_2-1 schema=1 rate_hz=100 model_sha256={api.MODEL_SHA}\n')
            writer = csv.writer(stream)
            writer.writerow(api.HEADER)
            writer.writerows(self.rows)

    def test_finite_two_cycle_boundaries_and_explicit_group_masks(self):
        self.write()
        result = api.csv_details(self.path, 2)
        self.assertEqual([gate['after_index'] for gate in result['boundaries']], [299, 649, 999, 1349, 1699])
        self.assertEqual([gate['next_source_index'] for gate in result['boundaries']], [300, 650, 1000, 1350, 1700])
        self.assertEqual([gate['next_group'] for gate in result['boundaries']], ['A', 'B', 'A', 'B', ''])
        self.assertFalse(result['suction_integration'])
        self.assertFalse(result['physical_contact_verified'])

    def test_bad_group_phase_source_torque_gate_or_timestamp_is_rejected(self):
        for row, column, value in ((300, 51, 1), (650, 1, 'R5_BIPED_A_LIFT'), (30, 0, 9.),
                                   (400, 35, .1), (649, 20, .01), (650, 4, .004),
                                   (650, 20, .03), (500, 6, .1), (500, 4, math.nan)):
            with self.subTest(row=row, column=column):
                before = self.rows[row][column]
                self.rows[row][column] = value
                self.write()
                with self.assertRaises((RuntimeError, ValueError)):
                    api.csv_details(self.path, 2)
                self.rows[row][column] = before

    def test_runtime_missing_cache_never_generates_or_compiles(self):
        identity = api.context(2)
        self.assertEqual(identity['j2_lift_deg'], 35)
        self.assertEqual(identity['j1_swing_deg'], 40)
        for index, gate, legs in ((467, 649, (0, 3)), (817, 999, (1, 2)),
                                  (1167, 1349, (0, 3)), (1517, 1699, (1, 2))):
            for leg in legs:
                self.rows[index][4+4*leg] = math.radians((-1 if leg % 2 else 1)*35)
            for leg, sign in enumerate((-1, 1, -1, 1)):
                endpoint = math.radians(sign*(40 if leg in legs else -3))
                for i in range(gate-1, min(gate+2, len(self.rows))):
                    self.rows[i][3+4*leg] = endpoint
                    self.rows[i][5+4*leg] = -.9*endpoint
        root = Path(self.folder.name)
        key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]
        path = root/'runtime/R5_biped/stages'/f'forward_cycles_2_{key}.csv'
        path.parent.mkdir(parents=True)
        self.path = path
        self.write()
        metadata = dict(identity, **api.csv_details(path, 2, lift_deg=35, swing_deg=40), csv_sha256=api.sha(path))
        Path(str(path)+'.manifest.json').write_text(json.dumps(metadata), encoding='utf-8')
        with patch.object(api, 'ROOT', root), patch.object(api, 'source_identity', return_value=identity['source_sha256']), \
             patch.object(api.subprocess, 'run') as execute:
            self.assertEqual(api.prepared(2, generate=False), path)
            with self.assertRaisesRegex(RuntimeError, '--lift-angle-deg 60.*未发送动作'):
                api.prepared(2, generate=False, lift_deg=60)
            with self.assertRaisesRegex(RuntimeError, '--lift-angle-deg 60 --j1-swing-deg 25.*未发送动作'):
                api.prepared(2, generate=False, lift_deg=60, swing_deg=25)
            execute.assert_not_called()

    def test_swing_selection_changes_cache_identity_only_for_the_60_degree_trial(self):
        base = api.context(2, lift_deg=60)
        trial = api.context(2, lift_deg=60, swing_deg=25)
        self.assertEqual(dict(base, j1_swing_deg=25), trial)
        self.assertEqual(base['j1_swing_deg'], 40)
        with self.assertRaisesRegex(RuntimeError, '--lift-angle-deg 60'):
            api.context(2, swing_deg=25)

    def test_declared_profile_and_existing_source_manifest(self):
        self.assertEqual(api.load_profile()['groups'], {'A': {'legs': [0, 3], 'cups': [4, 8]}, 'B': {'legs': [1, 2], 'cups': [12, 16]}})
        self.assertEqual(len(api.source_identity()), 64)
        for count in (1, True, 6, 12):
            with self.assertRaises(RuntimeError):
                api.cycles_value(count)

    def test_g2_is_generated_separately_and_corrupt_cache_is_rejected(self):
        sys.path.insert(0, str(api.ROOT))
        try:
            from embedded_sim.r5.biped import g2_cache
        finally:
            sys.path.pop(0)
        for group, gate in enumerate((649, 999, 1349, 1699)):
            active = (0, 3) if group % 2 == 0 else (1, 2)
            for leg in range(4):
                endpoint = math.radians((1 if leg % 2 else -1)*(25 if leg in active else -3))
                self.rows[gate][3+4*leg] = endpoint
                self.rows[gate][5+4*leg] = -.9*endpoint
        self.write()
        before = self.path.read_bytes()
        with patch.object(g2_cache.legacy, 'prepared', return_value=self.path) as source:
            path = g2_cache.prepared(2, generate=True, timing='g2')
            source.assert_called_once_with(2, generate=False, lift_deg=60, swing_deg=25)
            self.assertNotEqual(path, self.path)
            self.assertEqual(self.path.read_bytes(), before)
            metadata = json.loads(path.with_suffix('.csv.manifest.json').read_text(encoding='utf-8'))
            self.assertEqual(metadata['stage_revision'], 3)
            self.assertEqual(metadata['rows'], 2100)
            self.assertEqual([b['after_index'] for b in metadata['boundaries']], [299, 749, 1199, 1649, 2099])
            with path.open(encoding='utf-8', newline='') as stream:
                next(stream)
                samples = list(csv.DictReader(stream))
            for leg, half_start, first, peak, settled, peak_deg, hold_deg in (
                ('front_left', 300, 236, 301, 331, -6.5, -3.6),
                ('front_right', 750, 234, 298, 329, 8., 4.),
                ('rear_left', 750, 236, 299, 330, -7.5, -4.),
                ('rear_right', 300, 236, 300, 330, 3., 1.5),
            ):
                q_key, dq_key = leg+'_j4_q_cmd_rad', leg+'_j4_dq_cmd_rad_s'
                for index, angle in ((299, 0.), (half_start+first, 0.), (half_start+peak, peak_deg),
                                     (half_start+settled, hold_deg), (half_start+449, hold_deg),
                                     (half_start+900+first, hold_deg), (half_start+900+peak, peak_deg)):
                    with self.subTest(leg=leg, index=index):
                        self.assertAlmostEqual(math.degrees(float(samples[index][q_key])), angle)
                        self.assertEqual(float(samples[index][dq_key]), 0.)
                velocity = float(samples[half_start+(first+peak)//2][dq_key])
                self.assertGreater(velocity*peak_deg, 0.)
            self.assertEqual(g2_cache.prepared(2, timing='g2'), path)
            with path.open('a', encoding='utf-8') as stream:
                stream.write('changed\n')
            with self.assertRaisesRegex(RuntimeError, 'G2分段缓存'):
                g2_cache.prepared(2, timing='g2')


class ClientContract(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location('biped_client_contract', api.ROOT/'scripts/r5_biped_control.py')
        self.client = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.client)
        self.service, self.planner = Mock(), Mock()
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name)/'stages.csv'
        Path(str(self.path)+'.manifest.json').write_text(
            '{"boundaries":[],"j2_lift_deg":60,"j1_swing_deg":25}', encoding='utf-8')
        self.planner.prepared.return_value = self.path
        self.service.call.return_value = 'OK accepted'
        self.state = dict(state='WAIT', ready=True, home_verified=True, stage_active=False, stage_profile='none',
                          r5_biped_stages_supported=True, biped_stage_revision=1, stage_session='process', stage_run=3, stage_gate=2)
        self.service.status.return_value = self.state
        loader = patch.object(self.client, 'load', return_value=self.service)
        loader.start()
        self.addCleanup(loader.stop)
        cache = patch.object(self.client.g2_cache, 'prepared', self.planner.prepared)
        cache.start()
        self.addCleanup(cache.stop)

    def test_start_reuses_cache_and_does_not_start_service_or_suction(self):
        self.client.main(['start', '--cycles', '2', '--supported-test', '--no-watch'])
        self.planner.prepared.assert_called_once_with(2, lift_deg=None, swing_deg=None, timing=None)
        self.service.call.assert_called_once_with('biped-start 2 '+str(self.path))

    def test_g2_start_requires_new_backend_and_selects_g2_cache(self):
        options = ['start', '--cycles', '2', '--timing', 'g2', '--supported-test', '--no-watch']
        for revision in (1, 2):
            self.state['biped_stage_revision'] = revision
            with self.assertRaisesRegex(RuntimeError, 'G2'):
                self.client.main(options)
        self.service.call.assert_not_called()
        self.planner.prepared.assert_not_called()
        self.state['biped_stage_revision'] = 3
        self.client.main(options)
        self.planner.prepared.assert_called_once_with(2, lift_deg=None, swing_deg=None, timing='g2')
        self.service.call.assert_called_once_with('biped-start-g2 2 '+str(self.path))

    def test_motion_requires_supported_test_and_does_not_take_single_leg_permit(self):
        with self.assertRaises(RuntimeError):
            self.client.main(['start', '--no-watch'])
        self.state.update(stage_active=True, stage_ready=True, stage_profile='r5_single_leg')
        with self.assertRaises(RuntimeError):
            self.client.main(['next', '--supported-test', '--no-watch'])
        with self.assertRaises(RuntimeError):
            self.client.main(['hold'])
        self.service.call.assert_not_called()

    def test_pair_next_has_session_run_gate_and_rejects_fault(self):
        self.state.update(stage_active=True, stage_ready=True, stage_profile='r5_biped')
        self.client.main(['next', '--supported-test', '--no-watch'])
        self.service.call.assert_called_once_with('biped-next process 3 2')
        self.service.call.reset_mock()
        self.state['fault_hold'] = True
        with self.assertRaises(RuntimeError):
            self.client.main(['next', '--supported-test', '--no-watch'])
        self.service.call.assert_not_called()

    def test_prepare_is_explicit_maintenance_and_has_no_motor_request(self):
        options = ['prepare', '--cycles', '4', '--lift-angle-deg', '60']
        with self.assertRaisesRegex(ValueError, '已合并'):
            self.client.main([*options, '--j1-swing-deg', '40'])
        self.service.require_preparation_idle.assert_not_called()
        self.planner.prepared.assert_not_called()
        self.client.main(options)
        self.service.require_preparation_idle.assert_called_once()
        self.planner.prepared.assert_called_once_with(4, generate=True, lift_deg=60, swing_deg=25, timing=None)
        self.service.call.assert_not_called()


class NativeExport(unittest.TestCase):
    def test_original_source_q_and_all_pair_boundaries(self):
        if not BINARY:
            self.skipTest('Explicit board-built --binary required')
        for cycles in (2, 8):
            with self.subTest(cycles=cycles), tempfile.TemporaryDirectory() as folder:
                path = Path(folder)/'stages.csv'
                subprocess.run([BINARY, '--cycles', str(cycles), '--output', str(path)], check=True)
                result = api.csv_details(path, cycles, lift_deg=35, swing_deg=40)
                self.assertEqual(result['rows'], 300+700*cycles)
                self.assertEqual(len(result['boundaries']), 2*cycles+1)
                identity = json.loads(Path(str(path)+'.source.json').read_text(encoding='utf-8'))
                self.assertEqual(identity['source_sha256'], api.source_identity())
                self.assertEqual(identity['j2_lift_deg'], 35)
                self.assertEqual(identity['j1_swing_deg'], 40)
                oracle = api.UPSTREAM/'reference/frozen_C_position_commands_100hz.csv'
                with path.open(newline='') as stream, oracle.open(newline='') as original:
                    stream.readline()
                    exported, source = csv.DictReader(stream), csv.DictReader(original)
                    for count, row in enumerate(exported, 1):
                        expected = next(source)
                        self.assertAlmostEqual(float(row['t_s']), float(expected['time_s']), places=9)
                        for name in api.NAMES:
                            self.assertLessEqual(abs(float(row[name+'_q_cmd_rad'])-float(expected[name+'_q_target_rad'])), 1e-8)
                    self.assertEqual(count, 300+700*cycles)

    def test_lift60_scales_only_j2_position_and_velocity(self):
        if not BINARY:
            self.skipTest('Explicit board-built --binary required')
        with tempfile.TemporaryDirectory() as folder:
            baseline, trial = (Path(folder)/f'lift{angle}.csv' for angle in (35, 60))
            for path, angle in ((baseline, 35), (trial, 60)):
                subprocess.run([BINARY, '--cycles', '8', '--output', str(path),
                                '--lift-angle-deg', str(angle)], check=True)
                meta = json.loads(Path(str(path)+'.source.json').read_text(encoding='utf-8'))
                self.assertEqual(meta['j2_lift_deg'], angle)
            self.assertEqual(api.csv_details(baseline, 8, lift_deg=35), api.csv_details(trial, 8, lift_deg=60))
            with self.assertRaisesRegex(RuntimeError, 'J2'):
                api.csv_details(baseline, 8, lift_deg=60)
            j2_fields = {f'{leg}_j2{suffix}' for leg in api.LEGS for suffix in ('_q_cmd_rad', '_dq_cmd_rad_s')}
            with baseline.open(newline='') as old, trial.open(newline='') as new:
                self.assertEqual(old.readline(), new.readline())
                for row35, row60 in zip(csv.DictReader(old), csv.DictReader(new)):
                    for key in api.HEADER:
                        if key in j2_fields:
                            self.assertAlmostEqual(float(row60[key]), float(row35[key])*(60/35), delta=1e-12)
                        else:
                            self.assertEqual(row35[key], row60[key])

    def test_j1_25_reuses_the_original_horizontal_curve_between_new_endpoints(self):
        if not BINARY:
            self.skipTest('Explicit board-built --binary required')
        with tempfile.TemporaryDirectory() as folder:
            paths = [Path(folder)/f'swing{angle}.csv' for angle in (40, 25)]
            rows, boundaries = [], []
            for path, swing in zip(paths, (40, 25)):
                subprocess.run([BINARY, '--cycles', '8', '--output', str(path),
                                '--lift-angle-deg', '60', '--j1-swing-deg', str(swing)], check=True)
                receipt = json.loads(Path(str(path)+'.source.json').read_text(encoding='utf-8'))
                self.assertEqual(receipt['j1_swing_deg'], swing)
                boundaries.append(api.csv_details(path, 8, lift_deg=60, swing_deg=swing)['boundaries'])
                with path.open(newline='') as stream:
                    stream.readline()
                    rows.append(list(csv.DictReader(stream)))
            self.assertEqual(*boundaries)
            with self.assertRaisesRegex(RuntimeError, 'J1'):
                api.csv_details(paths[0], 8, lift_deg=60, swing_deg=25)

            joints = [f'{leg}_j{j}' for leg in api.LEGS for j in (1, 3)]
            horizontal = {name+suffix for name in joints for suffix in ('_q_cmd_rad', '_dq_cmd_rad_s')}
            unchanged = set(api.HEADER)-horizontal
            before, after = rows
            for index, (old, new) in enumerate(zip(before, after)):
                self.assertTrue(all(new[key] == old[key] for key in unchanged), index)
                if index < api.HOME:
                    continue
                start = api.HOME-1 + (index-api.HOME)//api.HALF*api.HALF
                end = start+api.HALF
                for joint in joints:
                    q, dq = joint+'_q_cmd_rad', joint+'_dq_cmd_rad_s'
                    old_start, new_start = float(before[start][q]), float(after[start][q])
                    ratio = (float(after[end][q])-new_start)/(float(before[end][q])-old_start)
                    self.assertAlmostEqual(float(new[q]), new_start+(float(old[q])-old_start)*ratio, delta=1e-12)
                    self.assertAlmostEqual(float(new[dq]), float(old[dq])*ratio, delta=1e-12)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--binary')
    options, rest = parser.parse_known_args()
    BINARY = options.binary
    unittest.main(argv=[sys.argv[0], *rest])
