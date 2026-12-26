# 功能与用途：自动化回归：检查联合控制的电机与吸盘通信格式及联合控制IPC，用于板端或隔离测试环境中的功能验证。
"""Use private Unix sockets for both production wire formats. No device files."""
import json
from dataclasses import replace
import hashlib
import os
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from fixture import Rig, board
from coordination import job
from coordination import ownership
from suction_app.protocol import SensorError


class LocalServers:
    def __init__(self, realtime=False):
        self.rig = Rig()
        self.realtime = realtime
        if realtime:
            self.rig.t = time.monotonic()
            self.rig.sample()
        self.tmp = tempfile.TemporaryDirectory()
        base = Path(self.tmp.name)
        self.motor_address, self.gas_address = str(base/'m'),str(base/'g')
        self.motor = socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
        self.motor.bind(self.motor_address)
        self.gas = socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        self.gas.bind(self.gas_address)
        self.gas.listen(2)
        self.halt = threading.Event()
        self.requests = []
        self.errors = []
        self.drop_next_ack = False
        self.threads = []
        for sock, handler in ((self.motor,self.motor_loop),(self.gas,self.gas_loop)):
            sock.settimeout(.05)
            thread=threading.Thread(target=handler,daemon=True)
            thread.start()
            self.threads.append(thread)

    def ports(self):
        return board.Board(self.rig.settings,self.rig.policy,self.motor_address)

    def motor_loop(self):
        while not self.halt.is_set():
            try:
                packet, peer = self.motor.recvfrom(257)
            except socket.timeout:
                continue
            try:
                cmd = packet.decode()
                if cmd == 'status':
                    reply = 'OK\n'+json.dumps(self.rig.motor_status())
                else:
                    reply = self.rig.motor_action(cmd)
                    if self.drop_next_ack and cmd.startswith('stage-next '):
                        self.drop_next_ack=False
                        continue
                self.motor.sendto(reply.encode(),peer)
            except Exception as error:
                self.errors.append(str(error))

    def gas_loop(self):
        while not self.halt.is_set():
            try:
                conn,_=self.gas.accept()
            except socket.timeout:
                continue
            with conn:
                conn.settimeout(.5)
                try:
                    with conn.makefile('rb') as stream:
                        req=json.loads(stream.readline(8192))
                    if self.realtime:
                        self.rig.t=time.monotonic()
                        if self.rig.t-self.rig.last_sample>=.3:
                            self.rig.sample()
                    if req['action']=='status':
                        reply=dict(ok=True,status=self.rig.gas_status())
                    else:
                        self.requests.append(req)
                        assert req['action']=='suction_stage'
                        assert req['config_sha256']==self.rig.settings.sha256
                        assert req['config']==str(self.rig.settings.path)
                        assert req['project_root']==str(board.PROJECT)
                        reply=self.rig.gas_request(req)
                except Exception as error:
                    self.errors.append(str(error))
                    reply=dict(ok=False,error=str(error),status=self.rig.gas_status())
                conn.sendall(json.dumps(reply).encode()+b'\n')

    def close(self):
        self.halt.set()
        for thread in self.threads:
            thread.join(1)
        self.motor.close()
        self.gas.close()
        self.tmp.cleanup()


class CombinedUnix(unittest.TestCase):
    def setUp(self):
        self.servers=LocalServers()
        self.addCleanup(self.servers.close)
        private_address=patch.object(board.manual,'SOCKET',self.servers.gas_address)
        private_address.start()
        self.addCleanup(private_address.stop)

    def test_whole_sequence_uses_real_protocols_and_suction_state_machine(self):
        s=self.servers
        with s.ports() as io:
            s.rig.controller(ports=io).run()
        self.assertEqual([r['stage_command'] for r in s.requests],['prepare','release','attach'])
        self.assertEqual(len({r['request_id'] for r in s.requests}),3)
        self.assertTrue(s.rig.gas_status()['stage']['body_ready'])
        self.assertEqual(s.rig.m['state'],'STAGE_COMPLETE')
        self.assertEqual(s.errors,[])

    def test_detached_body_trial_cancels_lift_and_preserves_four_pumps(self):
        s=self.servers
        base=Path(s.tmp.name)
        folder=base/'body-run'
        folder.mkdir(mode=0o700)
        s.rig.private_cache=folder
        cache, config=base/'body.csv',base/'body.conf'
        cache.write_bytes(b'fixture reference')
        config.write_bytes(b'fixture config')
        s.rig.plan=replace(s.rig.plan,path=str(cache),sha=hashlib.sha256(cache.read_bytes()).hexdigest(),
                           motor_config_sha=hashlib.sha256(config.read_bytes()).hexdigest())
        s.rig.m['config']=str(config)
        s.realtime=True
        s.rig.t=time.monotonic()
        s.rig.sample()
        with patch.object(board.motor,'CONFIG',config),patch.object(board.motor,'SOCKET',s.motor_address), \
             patch.object(board.Board,'installed',side_effect=s.ports),patch.object(job,'ROOT',base), \
             patch.object(job,'run_dir',return_value=folder):
            started=job._start(plan_loader=lambda:s.rig.plan,body_only=True)
            try:
                deadline=time.monotonic()+15
                while time.monotonic()<deadline:
                    last=job.status(folder)
                    if not last['active']:break
                    time.sleep(.05)
                self.assertEqual(last['phase'],'BODY_TEST_COMPLETE',last.get('reason'))
                self.assertTrue(last['body_end_checked'])
                self.assertTrue(last['hold_checked'])
                self.assertTrue(last['suction_retired'])
                self.assertEqual(last['motor']['state'],'CURRENT_HOLD')
                self.assertEqual(last['motor']['stage_gate'],2)
                self.assertEqual(last['motor']['completed_steps'],0)
                self.assertEqual(s.rig.motion[-1],'hold')
                self.assertEqual(len(s.rig.motion),3)
                self.assertEqual([r['stage_command'] for r in s.requests],['prepare','cancel'])
                self.assertEqual(s.rig.relay.coils,[True]*4+[False]*4)
                self.assertFalse(s.rig.stage.active)
                self.assertTrue(s.rig.m['stage_cancelled'])
                self.assertEqual(s.errors,[])
            finally:
                if job.status(folder)['active']:
                    job.stop(folder)
                os.waitpid(started['supervisor_pid'],0)

    def test_standalone_client_reads_status_and_rejects_a_different_config(self):
        s=self.servers
        with patch.object(ownership,'run_dir',return_value=Path(s.tmp.name)):
            self.assertEqual(board.manual.call()['status']['stage']['session'],s.rig.stage.session)
            wrong=replace(s.rig.settings,sha256='old-configuration')
            with self.assertRaises(SensorError):
                board.manual.call('pump',[4],wrong)
        self.assertEqual(s.requests,[])

    def test_lost_motor_ack_freezes_only_owned_run_and_preserves_suction(self):
        s=self.servers
        anchor=s.rig.anchor()
        s.drop_next_ack=True
        with s.ports() as io,self.assertRaisesRegex(RuntimeError,'电机IPC'):
            s.rig.controller(ports=io).run()
        writes=list(s.rig.relay.writes)
        ok, detail = board.freeze_owned_motor(anchor,s.ports)
        self.assertTrue(ok,detail)
        self.assertIn('CURRENT_HOLD',detail)
        requests=[r['request_id'] for r in s.requests]
        # A later intent was logged but its write was never accepted.
        ok, detail = board.retire_suction(anchor,requests+['unsent-intent'],s.ports)
        self.assertTrue(ok,detail)
        self.assertIn('已撤销',detail)
        self.assertEqual(len([cmd for cmd in s.rig.motion if cmd.startswith('stage-next')]),1)
        self.assertEqual(s.rig.motion[-1],'hold')
        self.assertEqual(s.rig.relay.writes,writes)
        self.assertFalse(s.rig.stage.active)
        self.assertEqual(s.errors,[])

    def test_missing_socket_and_replaced_native_session_are_explicit(self):
        s=self.servers
        with self.assertRaises(FileNotFoundError):
            with board.Board(s.rig.settings,s.rig.policy,s.motor_address+'-gone'):
                self.fail('missing endpoint accepted')
        anchor=s.rig.anchor()
        s.rig.m.update(stage_session='new-native-session',stage_run=anchor['motor_run'],stage_active=True)
        ok, detail = board.freeze_owned_motor(anchor,s.ports)
        self.assertFalse(ok)
        self.assertIn('非本任务',detail)
        self.assertEqual(s.rig.motion,[])

    def test_detached_job_reaches_final_persistent_state_over_private_ipc(self):
        s=self.servers
        base=Path(s.tmp.name)
        folder=base/'run'
        folder.mkdir(mode=0o700)
        s.rig.private_cache=folder
        cache, config=base/'fixture.csv',base/'fixture.conf'
        cache.write_bytes(b'fixture reference')
        config.write_bytes(b'fixture config')
        s.rig.plan=replace(s.rig.plan,path=str(cache),sha=hashlib.sha256(cache.read_bytes()).hexdigest(),
                           motor_config_sha=hashlib.sha256(config.read_bytes()).hexdigest())
        s.rig.m['config']=str(config)
        s.realtime=True
        s.rig.t=time.monotonic()
        s.rig.sample()
        # Every endpoint, config and output directory for descendants is private.
        with patch.object(board.motor,'CONFIG',config),patch.object(board.motor,'SOCKET',s.motor_address), \
             patch.object(board.Board,'installed',side_effect=s.ports),patch.object(job,'ROOT',base), \
             patch.object(job,'run_dir',return_value=folder):
            started=job._start(2.,lambda: s.rig.plan)
            try:
                deadline=time.monotonic()+15
                while time.monotonic()<deadline:
                    last=job.status(folder)
                    if not last['active']:break
                    time.sleep(.05)
                self.assertEqual(last['phase'],'COMPLETE',last.get('reason'))
                self.assertTrue(last['suction']['body_ready'])
                self.assertEqual(last['motor']['stage_gate'],3)
                lines=[json.loads(line) for line in Path(last['log']).read_text(encoding='utf-8').splitlines()]
                intents=[row['action']['motor_command'] for row in lines if (row.get('action') or {}).get('motor_command')]
                self.assertEqual(intents,s.rig.motion)
            finally:
                if job.status(folder)['active']:
                    job.stop(folder)
                os.waitpid(started['supervisor_pid'],0)
