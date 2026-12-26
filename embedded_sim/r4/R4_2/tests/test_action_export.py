# 功能与用途：自动化回归：检查控制器的R4_2转向与前进导出的独立动作契约，用于板端或隔离测试环境中的功能验证。
"""Finite turn exporter contract; no serial or motor commands."""
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

TURN = Path(sys.argv.pop(1)).resolve()
FORWARD = Path(sys.argv.pop(1)).resolve()
SOURCE = Path(__file__).resolve().parents[1]


class ActionExportTest(unittest.TestCase):
    def export(self, path, direction, cycles):
        result = subprocess.run([str(TURN), '--direction', direction, '--cycles', str(cycles),
                                 '--hardware-trajectory', str(path)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        with path.open() as stream:
            identity = stream.readline()
            rows = list(csv.DictReader(stream))
        meta = json.loads(Path(str(path)+'.manifest.json').read_text())
        return identity, rows, meta

    def test_left_right_math_and_shared_model_are_preserved(self):
        with tempfile.TemporaryDirectory(dir=TURN.parent, prefix='turn-export-') as temp:
            root = Path(temp)
            baseline = root/'forward.csv'
            result = subprocess.run([str(FORWARD), '--cycles', '2', '--hardware-trajectory', str(baseline)],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            with baseline.open() as stream:
                identity = stream.readline()
                forward = list(csv.DictReader(stream))
            for direction in ('left', 'right'):
                for cycles in (1, 2):
                    path = root/f'{direction}_{cycles}.csv'
                    actual_identity, rows, meta = self.export(path, direction, cycles)
                    self.assertEqual(actual_identity, identity)
                    self.assertEqual(len(rows), 301+700*cycles)
                    self.assertEqual(meta['direction'], direction)
                    self.assertEqual(meta['csv_sha256'], hashlib.sha256(path.read_bytes()).hexdigest())
                    self.assertFalse(meta['yaw_feedback'])
                    self.assertIsNone(meta['target_yaw_degrees'])
                    self.assertEqual(len(meta['source_profile_sha256']), 64)
                    self.assertEqual(rows[-1]['phase'], 'COMPLETE_HOLD')
                    names = [key.removesuffix('_q_cmd_rad') for key in rows[0] if key.endswith('_q_cmd_rad')]
                    for tick, row in enumerate(rows):
                        self.assertAlmostEqual(float(row['t_s']), tick*.01, places=10)
                        for axis, name in enumerate(names):
                            left = axis//4 in (0, 2)
                            scale = -1. if direction == 'left' and left else -.85 if direction == 'right' and not left else 1.
                            if axis%4 not in (0, 2):
                                scale = 1.
                            for suffix in ('_q_cmd_rad', '_dq_cmd_rad_s'):
                                self.assertAlmostEqual(float(row[name+suffix]), scale*float(forward[tick][name+suffix]), places=10)
                            self.assertEqual(float(row[name+'_tau_ff_nm']), 0.)
                            if axis%4 == 3:
                                self.assertEqual(float(row[name+'_q_cmd_rad']), 0.)
                        if tick < len(rows)-1:
                            for leg in ('front_left', 'front_right', 'rear_left', 'rear_right'):
                                self.assertEqual(row[leg+'_support'], forward[tick][leg+'_support'])
                    self.assertTrue(all(float(rows[-1][name+'_dq_cmd_rad_s']) == 0. for name in names))
                    self.assertTrue(all(rows[-1][leg+'_support'] == '1' for leg in ('front_left', 'front_right', 'rear_left', 'rear_right')))
                    original = path.read_bytes()
                    reject = subprocess.run([str(TURN), '--direction', direction, '--hardware-trajectory', str(path)], capture_output=True)
                    self.assertNotEqual(reject.returncode, 0)
                    self.assertEqual(path.read_bytes(), original)


if __name__ == '__main__':
    unittest.main()
