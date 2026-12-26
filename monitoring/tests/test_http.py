# 功能与用途：自动化回归：检查网页监控的监控HTTP路由、授权与页面接口，用于板端或隔离测试环境中的功能验证。
import http.client
import json
import threading
import unittest
from unittest.mock import patch
import uuid

from monitoring.server import Dashboard


class FakeSampler:
    def snapshot(self):
        return dict(sequence=1, collector_age_s=0., task=dict(active=False, phase='IDLE'))

    def trends(self, since=0):
        return []


class HTTPBoundary(unittest.TestCase):
    def setUp(self):
        self.calls = []
        self.server = Dashboard(('127.0.0.1', 0), FakeSampler(), 'test-control',
                                lambda r: self.calls.append(r) or dict(ok=True))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.addCleanup(self.close)

    def close(self):
        self.server.shutdown(); self.thread.join(2); self.server.server_close()

    def call(self, method, target, data=None, headers=None):
        channel = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=2)
        try:
            channel.request(method, target, None if data is None else json.dumps(data), headers or {})
            response = channel.getresponse()
            return response.status, response.read()
        finally:
            channel.close()

    def body(self):
        return dict(op='start', steps=4, expected_job=None, request_id=uuid.uuid4().hex, boot_id=self.server.boot_id)

    def test_views_are_read_only_and_never_disclose_control_key(self):
        for target in ('/api/state', '/api/history', '/api/export'):
            status, data = self.call('GET', target)
            self.assertEqual(status, 200)
            self.assertNotIn(b'test-control', data)
        self.assertEqual(self.calls, [])

    def test_stream_must_authenticate_match_home_and_use_known_profile(self):
        headers={'Content-Type':'application/json','Connection':'Upgrade','Upgrade':'im6014-stick/1'}
        body=dict(boot_id=self.server.boot_id,profile='pair-v3',session='123-1',run=3)
        def send(**changes):
            return self.call('POST','/api/stick-stream',{**body,**changes},headers)[0]
        self.assertEqual(send(),403)
        headers['Authorization']='Bearer test-control'
        with patch('coordination.stick.control_session',side_effect=RuntimeError('stale HOME')) as opening:
            for changes in (dict(boot_id='stale'),dict(run=True),dict(isolated=True),dict(profile='pair-v2')):
                self.assertEqual(send(**changes),409)
            opening.assert_not_called()
            self.assertEqual(send(),409)
            opening.assert_called_once_with('pair-v3',expected=('123-1',3))
        self.assertFalse(self.calls)

    def test_stream_old_challenge_cannot_open_or_dispatch(self):
        from contextlib import nullcontext
        from coordination import stick
        session=stick.Session('pair-v3',dict(stage_session='s',stage_run=2),None,None,False)
        conn=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=2)
        with patch.object(stick,'control_session',return_value=nullcontext(session)), patch.object(session,'handle') as handle:
            try:
                conn.request('POST','/api/stick-stream',json.dumps(dict(boot_id=self.server.boot_id,
                             profile='pair-v3',session='s',run=2)),{'Content-Type':'application/json',
                             'Connection':'Upgrade','Upgrade':'im6014-stick/1','Authorization':'Bearer test-control'})
                with conn.sock.makefile('rb') as lines:
                    self.assertIn(b' 101 ',lines.readline())
                    while lines.readline().strip(): pass
                    self.assertEqual(json.loads(lines.readline())['stream'],1)
                    conn.sock.sendall(b'{"challenge":"old","direction":"-","profile":"pair-v3","confirm":"supported-detached"}\n')
                    self.assertIn('error',json.loads(lines.readline()))
                    handle.assert_not_called()
            finally:
                conn.close()

    def test_write_requires_key_and_matching_origin(self):
        self.assertEqual(self.call('POST', '/api/action', self.body(), {'Content-Type':'application/json'})[0], 403)
        headers = {'Content-Type':'application/json','Authorization':'Bearer test-control','Origin':'http://unrelated.invalid'}
        self.assertEqual(self.call('POST', '/api/action', self.body(), headers)[0], 403)
        self.assertEqual(self.calls, [])

    def test_motor_stop_authorization_and_receipt(self):
        body = dict(op='motor_estop', request_id=uuid.uuid4().hex, boot_id=self.server.boot_id)
        headers = {'Content-Type':'application/json'}
        self.assertEqual(self.call('POST', '/api/action', body, headers)[0], 403)
        self.assertEqual(self.calls, [])
        headers['Authorization'] = 'Bearer test-control'
        code, reply = self.call('POST', '/api/action', body, headers)
        self.assertEqual(code, 202)
        self.assertEqual(json.loads(reply)['status'], 'DONE')
        self.assertEqual([r['op'] for r in self.calls], ['motor_estop'])
        self.assertEqual(json.loads(self.call('GET', '/api/state')[1])['motor_estop']['revision'], 1)
        self.assertEqual(self.call('POST', '/api/action', dict(body, op='emergency-reset'), headers)[0], 409)

    def test_authorized_request_is_deduplicated(self):
        body = self.body()
        headers = {'Content-Type':'application/json','Authorization':'Bearer test-control'}
        self.assertEqual(self.call('POST', '/api/action', body, headers)[0], 202)
        self.assertEqual(self.call('POST', '/api/action', body, headers)[0], 202)
        self.server.actions.pool.shutdown(wait=True)
        self.assertEqual(len(self.calls), 1)

    def test_only_authorized_g20_probe_gets_offers_and_plain_reset_is_rejected(self):
        headers = {'X-G20-Reset':'1'}
        def state():
            return json.loads(self.call('GET', '/api/state', headers=headers)[1])['motor_estop']
        with patch('monitoring.server.emergency.status', side_effect=lambda:dict(revision=1, latched=True)), \
                patch.object(self.server.actions.reset_offers, 'issue', return_value={'ticket':'test'}) as issue:
            self.assertNotIn('reset', state())
            headers.clear()
            headers['Authorization'] = 'Bearer test-control'
            self.assertNotIn('reset', state())
            issue.assert_not_called()
            headers['X-G20-Reset'] = '1'
            self.assertEqual(state()['reset']['ticket'], 'test')
        headers['Content-Type'] = 'application/json'
        body = dict(op='motor_reset', request_id=uuid.uuid4().hex, boot_id=self.server.boot_id, confirmed=True)
        self.assertEqual(self.call('POST', '/api/action', body, headers)[0], 409)
        self.assertEqual(self.calls, [])

    def test_operation_receipt_requires_control_key(self):
        body = self.body()
        headers = {'Content-Type':'application/json','Authorization':'Bearer test-control'}
        self.assertEqual(self.call('POST', '/api/action', body, headers)[0], 202)
        target = '/api/requests/'+body['request_id']
        self.assertEqual(self.call('GET', target)[0], 403)
        self.assertEqual(self.call('GET', target, headers=headers)[0], 200)

    def test_paths_and_operations_cannot_access_arbitrary_files_or_commands(self):
        self.assertEqual(self.call('GET', '/../runtime/R5/hardware.conf')[0], 404)
        self.assertEqual(self.call('GET', '/', headers={'Host':'unrelated.invalid'})[0], 403)
        headers = {'Content-Type':'application/json','Authorization':'Bearer test-control'}
        self.assertEqual(self.call('POST', '/api/action', dict(self.body(), op='home'), headers)[0], 409)
        self.assertEqual(self.call('OPTIONS', '/api/action')[0], 405)
        self.assertEqual(self.calls, [])
