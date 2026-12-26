"""Motor stop tests use private temporary files, fake services and no hardware."""
from contextlib import nullcontext
import base64
import hashlib
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import uuid

from controllers.r5 import emergency
from monitoring.actions import Actions, run_worker, validate
from monitoring import g20_reset


class EmergencyStop(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        settings = patch.multiple(emergency, LATCH=self.root/'latch', MUTEX=str(self.root/'mutex'),
                                  SERVO=str(self.root/'fake.sock'), control_lock=lambda **kw: nullcontext())
        settings.start()
        self.addCleanup(settings.stop)

    def test_lock_persists_and_repeated_stops_do_not_release(self):
        emergency.require_clear()
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as server:
            server.bind(emergency.SERVO)
            server.settimeout(1)
            for _ in range(2):
                result = run_worker({'op': 'motor_estop'})
                self.assertTrue(result['ok'])
                self.assertTrue(result['stop_sent'])
                self.assertEqual(server.recv(32), b'stop')
                self.assertTrue(emergency.status()['latched'])
                with self.assertRaises(RuntimeError):
                    emergency.require_clear()

    def test_no_socket_still_latches_and_write_failure_is_not_success(self):
        result = emergency.engage()
        self.assertTrue(result['ok'])
        self.assertFalse(result['stop_sent'])
        with patch.object(emergency, 'LATCH', self.root/'missing'/'latch'):
            result = emergency.engage()
            self.assertFalse(result['ok'])
            self.assertTrue(result['unknown'])
        with patch.object(Path, 'lstat', side_effect=PermissionError):
            self.assertIsNone(emergency.status()['latched'])
            with self.assertRaises(RuntimeError):
                emergency.require_clear()

    def test_local_reset_checks_service_lock_new_stop_and_never_starts(self):
        self.assertTrue(emergency.engage()['ok'])
        with patch.object(os, 'geteuid', return_value=0), patch.object(emergency.subprocess, 'check_output') as show:
            with self.assertRaises(RuntimeError):
                emergency.reset(False)
            show.assert_not_called()
            show.return_value = 'MainPID=57\nActiveState=active\n'
            with self.assertRaises(RuntimeError):
                emergency.reset(True)
            show.return_value = 'MainPID=0\nActiveState=inactive\n'
            with emergency._lock(emergency.SERVO+'.lock'), self.assertRaises(BlockingIOError):
                emergency.reset(True)
            with self.assertRaises(RuntimeError):
                emergency.reset(True)
            self.assertTrue(emergency.status()['latched'])
            os.utime(emergency.LATCH, (1, 1))
            emergency.reset(True)
            self.assertFalse(emergency.status()['latched'])
            self.assertTrue(all(c.args[0][:2] == ['systemctl', 'show'] for c in show.call_args_list))

    def test_independent_from_pause_and_stale_telemetry(self):
        waiting = threading.Event()
        release = threading.Event()
        calls = []

        def run(payload):
            calls.append(payload['op'])
            if payload['op'] == 'stop':
                waiting.set()
                release.wait(3)
            return dict(ok=True)

        actions = Actions('boot', lambda: dict(collector_age_s=99), run)
        self.addCleanup(actions.close)
        self.addCleanup(release.set)
        actions.submit(dict(boot_id='boot', request_id=uuid.uuid4().hex, op='stop', job='a'*32))
        self.assertTrue(waiting.wait(1))
        request = dict(boot_id='boot', request_id=uuid.uuid4().hex, op='motor_estop')
        for _ in range(2):
            self.assertEqual(actions.submit(request)['status'], 'DONE')
        self.assertEqual(calls, ['stop', 'motor_estop'])
        with self.assertRaises(ValueError):
            actions.submit(dict(request, boot_id='old'))
        for extra in [dict(job='a'*32), dict(op='emergency-reset'), dict(confirmed=True)]:
            with self.assertRaises(ValueError):
                validate(dict(request, **extra))

    def test_reset_tickets_expire_are_single_use_and_require_same_stop(self):
        offers = g20_reset.Offers()
        sample = dict(task=dict(active=False))
        with patch.object(g20_reset, 'paired', return_value='a'*64), \
                patch.object(emergency, 'reset_event', return_value='b'*64), \
                patch.object(emergency, 'service_stopped', return_value=True), \
                patch.object(time, 'monotonic_ns') as clock:
            self.assertNotIn('ticket', offers.issue(dict(task=dict(active=True))))
            for duration, delay, changed, valid in [(2,0,False,False), (4,3,False,False),
                    (4,0,True,False), (31,0,False,False), (3,0,False,True)]:
                clock.return_value = 100*10**9
                start = offers.issue(sample)
                clock.return_value += duration*10**9
                end = offers.issue(sample)
                clock.return_value += delay*10**9
                req = dict(event='c'*64 if changed else start['event'], begin=start['ticket'],
                           issued=end['issued'], ticket=end['ticket'])
                if valid:
                    offers.consume(req)
                with self.assertRaises(ValueError):
                    offers.consume(req)

    def test_unknown_service_or_missing_pin_never_issues_reset_tickets(self):
        sample = dict(task=dict(active=False))
        with patch.object(g20_reset, 'PIN', self.root/'unpaired'):
            self.assertNotIn('ticket', g20_reset.Offers().issue(sample))
        with patch.object(g20_reset, 'paired', return_value='a'*64), \
                patch.object(emergency, 'reset_event', return_value='b'*64), \
                patch.object(emergency, 'service_stopped', return_value=False) as stopped:
            self.assertNotIn('ticket', g20_reset.Offers().issue(sample))
            stopped.side_effect = subprocess.TimeoutExpired('show', .6)
            self.assertNotIn('ticket', g20_reset.Offers().issue(sample))

    def test_g20_reset_rechecks_task_service_event_and_deadline_under_lock(self):
        with patch.object(os, 'geteuid', return_value=0), \
                patch('coordination.job.read_state') as task, \
                patch('coordination.ownership.run_dir', return_value=self.root), \
                patch.object(emergency, 'service_stopped') as stopped, \
                patch.object(emergency, 'reset_event') as event:
            emergency.LATCH.touch()
            os.utime(emergency.LATCH, (1,1))
            for active, idle, identity, wait in [(True,True,'a',2), (None,True,'a',2),
                    (False,False,'a',2), (False,True,'b',2), (False,True,'a',-1)]:
                task.return_value = dict(active=active)
                stopped.return_value, event.return_value = idle, identity
                with self.assertRaises(RuntimeError):
                    emergency.reset(True, expected_event='a', deadline=time.monotonic_ns()+wait*10**9)
                self.assertTrue(emergency.LATCH.exists())
            emergency.reset(True, expected_event='a', deadline=time.monotonic_ns()+10**9)
            self.assertFalse(emergency.LATCH.exists())

    def test_signature_is_bound_to_pinned_device_and_exact_request(self):
        # Temporary RSA key only. Never reads the production pin or releases the real latch.
        private = str(self.root/'test.pem')
        openssl = '/usr/bin/openssl'
        subprocess.run([openssl, 'genrsa', '-out', private, '2048'], check=True, capture_output=True)
        public = subprocess.check_output([openssl, 'rsa', '-in', private, '-pubout', '-outform', 'DER'],
                                         stderr=subprocess.PIPE)
        req = dict(op='motor_reset', boot_id='boot', request_id='1'*32, confirmed=True, event='b'*64,
                   begin='a'*64, ticket='c'*64, issued=str(time.monotonic_ns()),
                   public_key=base64.b64encode(public).decode())
        raw = ('im6014-g20-reset-v1\n'+'\n'.join(req[k] for k in
               ['event','begin','ticket','issued','request_id'])).encode('ascii')
        self.assertEqual(raw, g20_reset.message(req))
        signature = subprocess.run([openssl, 'dgst', '-sha256', '-sign', private], input=raw,
                                   capture_output=True, check=True).stdout
        req['proof'] = base64.b64encode(signature).decode()
        for extra in [dict(confirmed=False), dict(proof=''), dict(command='motor_start')]:
            with self.assertRaises(ValueError):
                validate(dict(req, **extra))
        with patch.object(g20_reset, 'paired', return_value='0'*64) as pin, \
                patch.object(emergency, 'reset') as reset:
            with self.assertRaises(ValueError):
                g20_reset.execute(req)
            pin.return_value = hashlib.sha256(public).hexdigest()
            with self.assertRaises(ValueError):
                g20_reset.execute(dict(req, event='f'*64))
            reset.assert_not_called()
            self.assertTrue(g20_reset.execute(validate(req))['ok'])
            reset.assert_called_once_with(True, expected_event=req['event'],
                                          deadline=int(req['issued'])+2*10**9)
