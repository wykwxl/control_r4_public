# 功能与用途：自动化回归：检查联合控制的人工操作Unix通信、分离任务与终端客户端，用于板端或隔离测试环境中的功能验证。
"""Private operator IPC, detached manual worker, and a real terminal client; no hardware."""
from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path
import pty
import select
import signal
import socket
import tempfile
import time
import unittest
from unittest.mock import patch
import uuid

from fixture import board
from test_unix import LocalServers
from coordination import job, manual_control, manual_ui, ownership
from coordination.manual_control import OperatorGate, request_advance


class ManualUnix(unittest.TestCase):
    def journal(self, directory):
        current=job.Journal(directory,dict(job=uuid.uuid4().hex,mode='manual_one_leg',phase='STARTING',
            active=True,reason='',motor_requested=False,suction_requests=[],log=str(directory/'events.jsonl')))
        current.publish()
        return current

    def test_queued_duplicate_datagrams_never_cross_a_stage_boundary(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory=Path(tmp)
            journal=self.journal(directory)
            with OperatorGate(journal) as gate, socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as client:
                gate.begin(0);gate.offer(True,'')
                client.bind('\0manual-test-'+uuid.uuid4().hex)
                client.connect(str(gate.path));client.settimeout(1.)
                requests=[dict(action='advance',job=journal.state['job'],step=0,offer=journal.state['manual']['offer'],
                               request_id=uuid.uuid4().hex,sent_at=time.monotonic()) for _ in range(2)]
                for request in requests:client.send(json.dumps(request).encode())
                self.assertTrue(gate.service_pending())
                replies=[json.loads(client.recv(4096)) for _ in requests]
                self.assertEqual([r['accepted'] for r in replies],[True,False])
                gate.begin(1);gate.offer(True,'')
                self.assertFalse(gate.service_pending())
                client.send(json.dumps(requests[0]).encode());gate.service_pending()
                self.assertFalse(json.loads(client.recv(4096))['accepted'])
                self.assertEqual(journal.state['manual']['state'],'WAIT_OPERATOR')

    def test_detached_manual_job_waits_for_every_button_and_logs_separate_durations(self):
        servers=LocalServers(realtime=True)
        self.addCleanup(servers.close)
        base=Path(servers.tmp.name)
        directory=base/'run';directory.mkdir(mode=0o700)
        servers.rig.private_cache=directory
        cache,config=base/'fixture.csv',base/'fixture.conf'
        cache.write_bytes(b'manual reference');config.write_bytes(b'manual config')
        servers.rig.plan=replace(servers.rig.plan,path=str(cache),sha=hashlib.sha256(cache.read_bytes()).hexdigest(),
                                motor_config_sha=hashlib.sha256(config.read_bytes()).hexdigest())
        servers.rig.m['config']=str(config)
        with patch.object(board.motor,'CONFIG',config),patch.object(board.motor,'SOCKET',servers.motor_address), \
             patch.object(board.manual,'SOCKET',servers.gas_address), \
             patch.object(board.Board,'installed',side_effect=servers.ports),patch.object(job,'ROOT',base), \
             patch.object(job,'run_dir',return_value=directory):
            started=job._start(plan_loader=lambda:servers.rig.plan,manual=True,supported_test=True)
            accepted=[];deadline=time.monotonic()+25
            try:
                while time.monotonic()<deadline:
                    state=job.status(directory)
                    if not state['active']:break
                    current=state.get('manual',{})
                    if current.get('ready'):
                        if not accepted:
                            time.sleep(.9)
                            state=job.status(directory)
                            self.assertTrue(state['active'])
                            self.assertLess(time.monotonic()-state['heartbeat'],.8)
                            self.assertEqual(servers.rig.motion,[])
                            self.assertEqual(servers.rig.air,[])
                        reply=request_advance(state,directory)
                        if reply['accepted']:accepted.append(reply['step'])
                    time.sleep(.03)
                state=job.status(directory)
                self.assertEqual(state['phase'],'COMPLETE',state.get('reason'))
                self.assertEqual(accepted,list(range(6)))
                history=state['manual']['history']
                self.assertEqual(len(history),6)
                self.assertGreaterEqual(history[0]['waiting_s'],.8)
                self.assertTrue(all(r['execution_s']>=0 for r in history))
                self.assertEqual(state['geometry_admission'],'supported_manual_trial')
                self.assertEqual(servers.rig.air,[('prepare',[4,8,12,16]),('release',[4]),('attach',[4])])
                self.assertEqual(len(servers.rig.motion),3)
                self.assertEqual(servers.rig.relay.coils,[True]*4+[False]*4)
                self.assertFalse(manual_control.operator_socket(directory,started['job']).exists())
                self.assertEqual(servers.errors,[])
            finally:
                if job.status(directory).get('active'):job.stop(directory,expected_job=started['job'])

    def test_terminal_drops_extra_enters_and_disconnect_does_not_cancel_background(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory=Path(tmp)
            journal=self.journal(directory)
            master,slave=pty.openpty()
            child=None
            try:
                with ownership.control_lock(exclusive=True,directory=directory),OperatorGate(journal) as gate, \
                     patch.object(job,'run_dir',return_value=directory), \
                     patch.object(manual_control,'run_dir',return_value=directory):
                    gate.begin(0);gate.offer(True,'')
                    child=os.fork()
                    if child==0:
                        os.close(master)
                        for fd in (0,1,2):os.dup2(slave,fd)
                        os.close(slave)
                        try:manual_ui.control(expected_job=journal.state['job'])
                        except KeyboardInterrupt:pass
                        except BaseException:os._exit(2)
                        os._exit(0)
                    os.close(slave);slave=None
                    output=b''
                    def until_prompt():
                        nonlocal output
                        deadline=time.monotonic()+4
                        while time.monotonic()<deadline:
                            readable,_,_=select.select([master],[],[],.05)
                            if readable:output+=os.read(master,8192)
                            if '按Enter执行'.encode() in output:return
                        self.fail('manual terminal did not offer a step')
                    until_prompt();output=b''
                    os.write(master,b'\n\n\n')
                    deadline=time.monotonic()+2
                    accepted=False
                    while time.monotonic()<deadline and not accepted:
                        accepted=gate.service_pending()
                        time.sleep(.01)
                    self.assertTrue(accepted)
                    # Complete a simulated action; previously typed newlines
                    # must not consume the newly offered step.
                    gate.begin(1);gate.offer(True,'')
                    deadline=time.monotonic()+.6
                    while time.monotonic()<deadline:
                        self.assertFalse(gate.service_pending())
                        readable,_,_=select.select([master],[],[],.02)
                        if readable:output+=os.read(master,8192)
                    self.assertEqual(journal.state['manual']['state'],'WAIT_OPERATOR')
                    os.kill(child,signal.SIGINT)
                    _,status=os.waitpid(child,0);child=None
                    self.assertEqual(os.waitstatus_to_exitcode(status),0)
                    self.assertTrue(job.status(directory)['active'])
                    self.assertFalse(job.stop_file(directory,journal.state['job']).exists())
            finally:
                if child is not None:
                    os.kill(child,signal.SIGKILL);os.waitpid(child,0)
                os.close(master)
                if slave is not None:os.close(slave)
