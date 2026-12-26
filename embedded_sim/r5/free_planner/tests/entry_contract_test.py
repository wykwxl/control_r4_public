"""Linux-only entry regression; all native commands are mocked, no hardware I/O."""
import importlib.util
import json
from pathlib import Path
import unittest
from unittest.mock import patch, Mock

spec = importlib.util.spec_from_file_location('free_planner_entry', Path(__file__).resolve().parents[1]/'run.py')
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)


class EntryContract(unittest.TestCase):
    def test_direction_and_first_leg_admission(self):
        self.assertEqual(entry.online_request('forward,backward', 'auto'), (['forward', 'backward'], 'auto'))
        self.assertEqual(entry.online_request('forward,backward', 'RR')[1], 'RR')
        for commands, leg in [('backward', 'FL'), ('left', 'FR'), ('right', 'RL'), ('', 'auto'), ('forward,,left', 'auto'), (','.join(['forward']*65), 'auto')]:
            with self.assertRaises(RuntimeError):
                entry.online_request(commands, leg)

    def test_check_routes_to_separate_binary(self):
        with patch.object(entry, 'require_binary'), patch.object(entry.subprocess, 'call', return_value=0) as call:
            self.assertEqual(entry.main(['online-check', '--commands', 'forward,backward']), 0)
            command = call.call_args.args[0]
            self.assertEqual(command[0], str(entry.BINARY))
            self.assertNotIn('--start-leg', command)
            self.assertNotIn('--hardware-trajectory', command)

    def test_dual_turn_replay_and_standard_default(self):
        identity = dict(servo_sha256=entry.source_identity(entry.SERVO_FILES))
        with patch.object(entry, 'require_binary', return_value=identity), \
                patch.object(entry.subprocess, 'call', return_value=0) as call:
            self.assertEqual(entry.main(['servo', '30', 'replay', 'Z', '--speed', 'optimized']), 0)
            self.assertEqual(call.call_args.args[0], [str(entry.BINARY), '--replay', '--keys', 'Z',
                                                     '--turn-profile', '30', '--speed', 'optimized'])
            with patch.dict(entry.os.environ, {'DISPLAY': ':1'}):
                self.assertEqual(entry.main(['servo']), 0)
            self.assertEqual(call.call_args.args[0], [str(entry.BINARY), '--online-stdin',
                                                     '--turn-profile', '15', '--speed', 'standard'])

    def test_servo_rejects_hardware_and_unsafe_combinations(self):
        for flags in (['hw'], ['replay', 'CZ'], ['plan', 'DA'], ['replay', 'A', '--start-leg', 'RR'],
                      ['replay', 'W', '--export-free-reference', 'invalid.csv'],
                      ['replay', 'W', '--hardware-trajectory', 'invalid.csv'], ['replay', 'W'*65]):
            with self.subTest(flags=flags), patch.object(entry, 'require_binary') as binary:
                with self.assertRaises(SystemExit):
                    entry.main(['servo', '30', *flags])
                binary.assert_not_called()

    def test_no_implicit_build_or_missing_binary_fallback(self):
        with patch.object(entry, 'BINARY', entry.HERE/'nonexistent-test-binary'), patch.object(entry.subprocess, 'run') as run:
            with self.assertRaises(RuntimeError):
                entry.require_binary()
            run.assert_not_called()

    def test_stale_binary_is_rejected(self):
        fake = Mock(stdout=json.dumps(dict(version='R5_1', scope='simulation_only', hardware_export=False)))
        with patch.object(entry, 'BINARY', Path(__file__)), patch.object(entry.subprocess, 'run', return_value=fake):
            with self.assertRaises(RuntimeError):
                entry.require_binary()

    def test_no_headless_interactive_fallback_or_hardware_arguments(self):
        with patch.dict(entry.os.environ, {}, clear=True), patch.object(entry, 'require_binary') as binary:
            with self.assertRaises(RuntimeError):
                entry.main(['online'])
            binary.assert_not_called()
        with self.assertRaises(RuntimeError):
            entry.main(['online', '--commands', 'forward'])
        with patch.object(entry, 'require_binary') as binary:
            with self.assertRaises(RuntimeError):
                entry.main(['online-check', '--commands', ''])
            binary.assert_not_called()
        with self.assertRaises(SystemExit):
            entry.main(['hw'])


if __name__ == '__main__':
    unittest.main()
