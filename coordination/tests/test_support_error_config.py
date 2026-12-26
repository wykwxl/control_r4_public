# 功能与用途：自动化回归：检查联合控制的停机维护时仅改停稳误差配置的契约，用于板端或隔离测试环境中的功能验证。
"""Offline single-key R5 config updates; never touches real calibration or services."""
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

from fixture import ROOT
from scripts import r5_support_error as update


class SupportErrorConfig(unittest.TestCase):
    def payload(self):
        return (b'zero_rad=1.1,2.2,3.3\r\ndirections=1,-1,1\r\nport_front_left=/dev/example\r\n'
                b'arrival_tolerance_deg=0.5\r\nsupport_gate_error_deg=0.5\r\n'
                b'stance_kp=60,60\r\ntorque_budget_nm=10,10\r\n')

    def test_atomic_update_preserves_calibration_other_parameters_and_line_endings(self):
        with tempfile.TemporaryDirectory() as folder:
            config=Path(folder)/'hardware.conf';payload=self.payload();config.write_bytes(payload)
            config.chmod(0o640)
            result=update.update_file(config,5.)
            self.assertTrue(result['changed'])
            self.assertEqual(config.read_bytes(),payload.replace(b'support_gate_error_deg=0.5',b'support_gate_error_deg=5'))
            self.assertEqual(Path(result['backup']).read_bytes(),payload)
            self.assertEqual(config.stat().st_mode&0o777,0o640)

    def test_nonfinite_boolean_zero_and_negative_values_never_write(self):
        with tempfile.TemporaryDirectory() as folder:
            config=Path(folder)/'hardware.conf';payload=self.payload();config.write_bytes(payload)
            for value in (True,float('nan'),float('inf'),0.,-1.):
                with self.subTest(value=value),self.assertRaises(ValueError):update.update_file(config,value)
                self.assertEqual(config.read_bytes(),payload)
            self.assertEqual(list(Path(folder).iterdir()),[config])

    def test_missing_duplicate_and_already_applied_keys_are_explicit(self):
        with tempfile.TemporaryDirectory() as folder:
            config=Path(folder)/'hardware.conf'
            for payload in (b'arrival_tolerance_deg=0.5\n',self.payload()+b'support_gate_error_deg=1\r\n'):
                config.write_bytes(payload)
                with self.assertRaises(ValueError):update.update_file(config,5.)
                self.assertEqual(config.read_bytes(),payload)
            payload=self.payload().replace(b'support_gate_error_deg=0.5',b'support_gate_error_deg=5')
            config.write_bytes(payload);stamp=config.stat().st_mtime_ns
            result=update.update_file(config,5.)
            self.assertFalse(result['changed']);self.assertIsNone(result['backup'])
            self.assertEqual(config.stat().st_mtime_ns,stamp)

    def test_failed_atomic_replace_preserves_original_and_backup(self):
        with tempfile.TemporaryDirectory() as folder:
            config=Path(folder)/'hardware.conf';payload=self.payload();config.write_bytes(payload)
            with patch.object(update.os,'replace',side_effect=OSError('injected replace failure')),self.assertRaises(OSError):
                update.update_file(config,5.)
            self.assertEqual(config.read_bytes(),payload)
            backups=list(Path(folder).glob('hardware.conf.before_support_error_*'))
            self.assertEqual(len(backups),1);self.assertEqual(backups[0].read_bytes(),payload)
            self.assertEqual(list(Path(folder).glob('.r5-support-error-*')),[])

    def test_active_service_and_unowned_socket_refuse_parameter_change(self):
        with tempfile.TemporaryDirectory() as folder:
            socket=Path(folder)/'servo.sock'
            service=SimpleNamespace(UNIT='test-unit',SOCKET=str(socket),require_preparation_idle=lambda:None)
            for state in ('active','activating','deactivating','reloading'):
                with patch.object(update.subprocess,'run',return_value=SimpleNamespace(stdout=state)),self.assertRaises(RuntimeError):
                    update.require_idle(service)
            socket.write_bytes(b'not a live service')
            with patch.object(update.subprocess,'run',return_value=SimpleNamespace(stdout='inactive')),self.assertRaises(RuntimeError):
                update.require_idle(service)
