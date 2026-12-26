"""Linux only. Synthetic FTDI responders on four PTYs. No live endpoints."""
import os
import tempfile
from pathlib import Path
import http.client
import json
import threading
from unittest.mock import patch
from concurrent.futures import ThreadPoolExecutor
from monitoring import server
from coordination import stick
from contextlib import ExitStack
import secrets
import subprocess
import time
import unittest
from coordination.ownership import run_dir
import stage_pty_test as stage


class Stick(stage.StagePTY):
    turn30_test_settings = dict(row.split('=', 1) for row in
        (stage.ROOT/'embedded_sim/r5/R5_1/tests/p002_reference.txt').read_text().splitlines())

    def test_live_status_and_loss_evidence(self):
        def compare():
            raw = self.rpc('stick-status')
            full = self.status()
            self.assertTrue(raw.startswith('OK\n'))
            small = json.loads(raw.split('\n',1)[1])
            self.assertLess(len(raw), 2048)
            self.assertEqual(small, {k: full[k] for k in small})
            self.assertGreater(full['cycle_totals']['complete'], 0)
            return small
        stick.motor_health(compare())
        self.channels[0].noise=True
        time.sleep(.12)
        stick.motor_health(compare())
        self.channels[0].noise=False
        self.channels[0].fault='drop'
        self.wait(lambda s:s['fault_hold'])
        state=compare()
        self.assertRegex(state['fault_reason'],r'CH1: .*rx_bytes=0 crc_bad=0 pending=1 late_us=\d+')
        self.assertEqual(state['channel_available'],[0,1,1,1])
        with self.assertRaises(RuntimeError):
            stick.motor_health(state)

    def exercise(self, profile, keys='ws'):
        planner = stage.ROOT/'build/R5_free/r5_stick_plan'
        proc = subprocess.Popen([str(planner),profile], cwd=self.root, stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE, text=True, stderr=subprocess.STDOUT)
        self.addCleanup(proc.stdout.close)
        self.addCleanup(proc.stdin.close)
        self.addCleanup(proc.wait)
        self.addCleanup(proc.kill)
        s = self.status()
        session, run = s['stage_session'], s['stage_run']
        self.assertTrue(self.rpc(f'stick-open {session} {run} {profile}').startswith('OK'))
        ticket = f'{session} {run+1}'
        self.assertTrue(self.rpc('home').startswith('ERR'))
        for gate,key in enumerate('-'+keys):
            if gate:
                proc.stdin.write(key+'\n')
                proc.stdin.flush()
            for line in proc.stdout:
                if line.startswith('@fault'):
                    self.fail(line)
                if line.strip()==f'@export {gate} {key}':
                    break
            else:
                self.fail('no validated export')
            nonce=secrets.token_hex(16)
            dest=run_dir()/('stick-'+nonce)
            self.addCleanup(dest.unlink,missing_ok=True)
            with os.fdopen(os.open(dest,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600),'wb') as out:
                out.write((self.root/'step.part').read_bytes())
            token=f'{ticket} {gate} {nonce}'
            reply=self.rpc(f'stick-load {token} {key}')
            self.assertTrue(reply.startswith('OK'),reply)
            s=self.wait(lambda s:s['stick_ready'] or s['request_error'])
            self.assertFalse(s['request_error'],s['request_error'])
            self.assertEqual(s['stage_gate'],gate)
            if profile=='v4-30-standard' and gate==1:
                self.assertTrue(self.rpc(f'stick-drop {token} extra').startswith('ERR'))
                self.assertEqual(self.rpc(f'stick-drop {token}').strip(),'OK unloaded')
                self.assertEqual(self.status()['state'],'STICK_IDLE')
                self.assertTrue(self.rpc(f'stick-go {token} {time.monotonic()}').startswith('ERR'))
                self.assertTrue(self.rpc(f'stick-drop {token}').startswith('ERR'))
                nonce=secrets.token_hex(16)
                dest=run_dir()/('stick-'+nonce)
                self.addCleanup(dest.unlink,missing_ok=True)
                with os.fdopen(os.open(dest,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600),'wb') as out:
                    out.write((self.root/'step.part').read_bytes())
                token=f'{ticket} {gate} {nonce}'
                self.assertTrue(self.rpc(f'stick-load {token} {key}').startswith('OK'))
                self.wait(lambda s:s['stick_ready'])
            self.assertTrue(self.rpc(f'stick-go {token} 0').startswith('ERR'))
            self.assertTrue(self.rpc(f'stick-go {token} {time.monotonic()}').startswith('OK'))
            self.assertTrue(self.rpc(f'stick-go {token} {time.monotonic()}').startswith('ERR'))
            if gate==len(keys):
                self.assertTrue(self.rpc('stick-close '+ticket).startswith('OK'))
            expected='STICK_PARK' if gate==len(keys) else 'STICK_IDLE'
            s=self.wait(lambda s:s['state'] in (expected,'FAULT_HOLD','STICK_BLOCKED'),18)
            self.assertEqual(s['state'],expected,str(s.get('request_error')))
            self.assertEqual(s['stage_gate'],gate+1)
            self.assertFalse(s['home_verified'])
            time.sleep(.35)
            self.assertEqual(self.status()['state'],expected)

    def through_console(self, profile):
        # Loopback HTTP -> isolated UNIX endpoint -> planner -> four native PTYs.
        # No live socket (including gas) or HTTP worker is used.
        with ExitStack() as cleanup:
            local=self.root/'local.sock'
            cleanup.callback(local.unlink,missing_ok=True)
            f=stick.finite
            cleanup.enter_context(patch.object(server,'STICK_SOCKET',str(local)))
            cleanup.enter_context(patch.object(f.motor,'CONFIG',self.config))
            cleanup.enter_context(patch.object(f.motor,'SOCKET',str(self.socket)))
            outputs=cleanup.enter_context(patch.object(f,'check_outputs'))
            initial=f.motor.status()
            self.assertEqual(initial['stage_session'],self.status()['stage_session'])
            pool=cleanup.enter_context(ThreadPoolExecutor(2))
            tmp=cleanup.enter_context(tempfile.TemporaryDirectory(dir=run_dir()))
            planner=stick.Planner(Path(tmp),profile)
            cleanup.callback(planner.reset)
            session=stick.Session(profile,initial,planner,pool,True)
            def serve():
                try:
                    stick.serve(session,local)
                finally:
                    if not session.closed:
                        session.close()
            peer=pool.submit(serve)
            cleanup.callback(setattr,session,'closed',True)
            httpd=server.Dashboard(('127.0.0.1',0),unittest.mock.Mock(),'fixture',lambda r:None)
            cleanup.callback(httpd.server_close)
            threading.Thread(target=httpd.serve_forever,daemon=True).start()
            cleanup.callback(httpd.shutdown)
            def post(payload,code=200,auth='fixture'):
                conn=http.client.HTTPConnection(*httpd.server_address,timeout=2)
                try:
                    conn.request('POST','/api/stick-live',json.dumps({'boot_id':httpd.boot_id,**payload}),
                                 {'Content-Type':'application/json','Authorization':'Bearer '+auth})
                    resp=conn.getresponse()
                    body=json.loads(resp.read())
                    self.assertEqual(resp.status,code,str(body))
                    return body
                finally:
                    conn.close()
            post({},403,'wrong')
            post({'boot_id':'old'},409)
            result=post(dict(profile=profile,direction='-',confirm='supported-detached'))
            def pulse(key):
                nonlocal result
                time.sleep(.08)
                result=post(dict(owner=result['owner'],seq=result['seq']+1,
                                 challenge=result['challenge'],direction=key))
            def until(key,phase):
                limit=time.monotonic()+55
                while result['phase']!=phase:
                    self.assertLess(time.monotonic(),limit,str(result))
                    pulse(key)
            until('-','hold')
            pulse('-')
            pulse('a')
            self.assertEqual(result['phase'],'planning')
            # A centered stick leaves the completed candidate private. Only
            # a new A request can load it, still without issuing stick-go.
            until('-','hold')
            self.assertEqual(session.preview[:2],('', 'a'))
            self.assertFalse(session.token)
            self.assertEqual(self.status()['state'],'STICK_IDLE')
            until('a','ready')
            for _ in range(4):
                pulse('-')
                self.assertEqual(result['phase'],'ready')
            self.assertEqual(self.status()['stage_gate'],1)
            pulse('w')
            until('w','moving')
            self.assertEqual(result['direction'],'w')
            until('s','hold')
            self.assertEqual(result['steps'],1)
            pulse('s')
            until('s','moving')
            self.assertEqual(result['direction'],'s')
            # Disconnect in mid-swing. No further heartbeat or close from client.
            with self.assertRaisesRegex(RuntimeError,'未收到新采样'):
                peer.result(timeout=3)
            s=self.wait(lambda s:s['state']=='STICK_PARK',18)
            self.assertEqual(s['stage_gate'],3)
            self.assertFalse(s['stage_active'])
            self.assertEqual(outputs.call_count,4)

    def stream(self, profile, late=False, centered=False, withdraw=False):
        # Real coordinator, lock, native planner and PTYs, never real motor or gas endpoints.
        with ExitStack() as cleanup:
            f=stick.finite
            cleanup.enter_context(patch.object(f.motor,'CONFIG',self.config))
            cleanup.enter_context(patch.object(f.motor,'SOCKET',str(self.socket)))
            cleanup.enter_context(patch.object(f.motor,'ensure_other_stopped'))
            cleanup.enter_context(patch.object(f.job,'read_state',return_value={'active':False}))
            outputs=cleanup.enter_context(patch.object(f,'check_outputs'))
            initial=f.motor.status()
            httpd=server.Dashboard(('127.0.0.1',0),unittest.mock.Mock(),'fixture',lambda r:None)
            httpd.daemon_threads=False
            cleanup.callback(httpd.server_close)
            threading.Thread(target=httpd.serve_forever,daemon=True).start()
            cleanup.callback(httpd.shutdown)
            conn=http.client.HTTPConnection(*httpd.server_address,timeout=4)
            cleanup.callback(conn.close)
            conn.request('POST','/api/stick-stream',json.dumps(dict(boot_id=httpd.boot_id,profile=profile,
                         session=initial['stage_session'],run=initial['stage_run'])),{
                         'Content-Type':'application/json','Authorization':'Bearer fixture',
                         'Upgrade':server.STICK_PROTOCOL,'Connection':'Upgrade'})
            reader=cleanup.enter_context(conn.sock.makefile('rb'))
            self.assertIn(b' 101 ',reader.readline())
            while reader.readline().strip(): pass
            hello=json.loads(reader.readline())
            self.assertEqual(hello['profile'],profile)
            self.assertEqual(self.status()['state'],'WAIT')
            def send(frame):
                conn.sock.sendall(json.dumps(frame).encode()+b'\n')
                response=json.loads(reader.readline())
                self.assertNotIn('error',response)
                return response
            result=send(dict(profile=profile,confirm='supported-detached',direction='-',challenge=hello['challenge']))
            def pulse(key):
                nonlocal result
                time.sleep(.10)
                result=send(dict(owner=result['owner'],seq=result['seq']+1,challenge=result['challenge'],direction=key,neutral=key=='-'))
            def until(key,phase):
                limit=time.monotonic()+55
                while result['phase']!=phase:
                    self.assertLess(time.monotonic(),limit)
                    pulse(key)
            until('-','hold')
            # An early deflection must not satisfy the post-settle centering requirement.
            pulse('w')
            self.assertFalse(result['centered'])
            pulse('-')
            self.assertTrue(result['centered'])
            until('w','moving')
            if withdraw:
                # Start a private W prediction before changing to S. Assert
                # the actual exporter acknowledgement in the captured log.
                for _ in range(4):
                    pulse('w')
                    self.assertEqual(result['phase'],'moving')
                    self.assertEqual(result['steps'],0)
                until('s','hold')
            elif centered:
                # Same reversal, but no hint until after the first landing.
                until('-','hold')
            elif late:
                for _ in range(3):
                    pulse('w')
                until('-','hold')
                for _ in range(5):
                    pulse('-')
                    self.assertEqual(result['phase'],'hold')
                self.assertEqual(self.status()['state'],'STICK_IDLE')
                self.assertEqual(self.status()['stage_gate'],2)
            else:
                until('s','hold')
            self.assertEqual(result['steps'],1)
            next_key='w' if late and profile!='pair-v3' else 's'
            start=time.monotonic()
            until(next_key,'moving')
            self.assertEqual(result['direction'],next_key)
            mode='withdraw' if withdraw else 'center' if centered else 'late' if late else 'early'
            print('RESUME',profile,'w'+next_key,'mode',mode,
                  'request_to_go_ms',round((time.monotonic()-start)*1000),flush=True)
            if profile=='pair-v3':
                reader.close()
                conn.close()
            else:
                self.assertIn('超时',json.loads(reader.readline())['error'])
            parked=self.wait(lambda s:s['state']=='STICK_PARK',18)
            self.assertEqual(parked['stage_gate'],3)
            self.assertFalse(parked['stage_active'])
            print('CYCLES',profile,parked['cycle_totals'],flush=True)
            self.assertEqual(outputs.call_count,5)
            self.assertTrue(all(c.args==(False,) for c in outputs.call_args_list))

    def test_stream_pair(self):
        self.stream('pair-v3')

    def test_stream_single(self):
        self.stream('v4-30-optimized')

    def test_withdraw_forward_preview_single(self):
        self.stream('v4-30-optimized',withdraw=True)

    def test_held_resume_single(self):
        self.stream('v4-30-standard',late=True)

    def test_late_reverse_pair(self):
        self.stream('pair-v3',late=True)

    def test_center_reverse_single(self):
        self.stream('v4-30-optimized',centered=True)

    def test_center_reverse_pair(self):
        self.stream('pair-v3',centered=True)

    def test_http_pair(self):
        self.through_console('pair-v3')

    def test_http_single(self):
        self.through_console('v4-30-optimized')

    def test_cruise_pair(self):
        self.exercise('pair-v3','wwwwssss')

    def test_right_standard(self):
        self.exercise('v4-30-standard','wwdddd')

    def test_reverse_return_standard(self):
        # Renew the left turn, reverse one placement, then re-enter left.
        self.exercise('v4-30-standard','d'*4+'a'*5+'sa')

    def test_right_optimized(self):
        self.exercise('v4-30-optimized','wwdddd')

    def test_transfer_left_optimized(self):
        self.exercise('v4-30-optimized','wwdwaaaa')

    def test_transfer_right_optimized(self):
        self.exercise('v4-30-optimized','wwdwdddd')

    def test_pair(self):
        self.exercise('pair-v3')

    def test_single(self):
        self.exercise('v4-30-optimized')


if __name__=='__main__':
    unittest.main(argv=['stick'],verbosity=2)
