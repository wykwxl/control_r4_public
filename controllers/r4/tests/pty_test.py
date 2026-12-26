# 功能与用途：自动化回归：检查控制器的原生电机执行器与四路假电机的端到端协议，用于板端或隔离测试环境中的功能验证。
"""Four independent physical PTYs, sixteen motors; no real devices/systemd."""
import csv
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest

BINARY=Path(sys.argv.pop(1)).resolve()
MODEL=Path(sys.argv.pop(1)).resolve()
PROJECT=Path(__file__).resolve().parents[3]
VERSION=os.environ.get('IM6014_R4_VERSION','R4_1')
OTHER='R4_2' if VERSION=='R4_1' else 'R4_1'
RATIO=38/3
SIGNS=[1,-1,1,-1]*4
ZEROS=[2+j*.1 for j in range(16)]
IDS=[1,2,3,4,1,2,3,4,5,6,7,8,5,6,7,8]

# No Python executes on the motor reply path. The native helper owns only four
# os.openpty() masters; this class handles assertions, inspection and injection.
RECORD=struct.Struct('<dBB20s')
FAULTS=(None,'driver','id','drop','delay','startup_stop','stuck_stop','invalid_mode','stop_with_error')

def _crc_table():
    table=[]
    for byte in range(256):
        value=byte<<24
        for _ in range(8):value=((value<<1)^(0x04c11db7 if value&0x80000000 else 0))&0xffffffff
        table.append(value)
    return tuple(table)

CRC_TABLE=_crc_table()

def crc(data):
    value=0xffffffff
    for word, in struct.iter_unpack('<I',data):
        value^=word
        for _ in range(4):value=((value<<8)&0xffffffff)^CRC_TABLE[value>>24]
    return value

class Positions:
    def __init__(self,channel):self.channel=channel;self.ids=tuple(IDS[4*channel.ch:4*channel.ch+4])
    def __iter__(self):return iter(self.ids)
    def __len__(self):return len(self.ids)
    def __getitem__(self,motor):
        values=list(map(float,self.channel.server.request(f'Q {self.channel.ch}').decode().split()))
        return values[self.ids.index(motor)]
    def __setitem__(self,motor,value):
        self.ids.index(motor)
        assert self.channel.server.request(f'P {self.channel.ch} {motor} {value:.17g}')==b'OK'

class Channel:
    def __init__(self,server,ch,master,anchor):
        self.server=server;self.ch=ch;self.master=master;self.anchor=anchor
        self.path=os.ttyname(anchor);self.q=Positions(self);self._frames=[];self._flags=[1,0,0,0]
    @property
    def frames(self):
        target=None
        while target is None or len(self._frames)<target:
            packet=self.server.request(f'FRAMES {self.ch} {len(self._frames)}')
            assert packet[:1]==b'F','bad native frame record header'
            total,count=struct.unpack_from('<II',packet,1)
            assert len(packet)==9+count*RECORD.size,'truncated native frame records'
            if target is None:target=total
            self._frames.extend(RECORD.iter_unpack(packet[9:]))
            assert count or len(self._frames)>=target,'native record cursor did not advance'
        return self._frames
    @property
    def error(self):return self.server.error
    def _flag(self,index,value):
        flags=self._flags.copy();flags[index]=value
        assert self.server.request('FLAGS {} {} {} {:.17g} {}'.format(self.ch,*flags))==b'OK'
        self._flags=flags
    @property
    def follow(self):return bool(self._flags[0])
    @follow.setter
    def follow(self,value):self._flag(0,int(bool(value)))
    @property
    def noise(self):return bool(self._flags[1])
    @noise.setter
    def noise(self,value):self._flag(1,int(bool(value)))
    @property
    def speed(self):return self._flags[2]
    @speed.setter
    def speed(self,value):self._flag(2,value)
    @property
    def fault(self):return FAULTS[self._flags[3]]
    @fault.setter
    def fault(self,value):self._flag(3,FAULTS.index(value))

class MotorServer:
    def __init__(self):
        if sys.byteorder!='little':raise RuntimeError('native PTY fixture requires little-endian host')
        helper=BINARY.parent/'r4_pty_motors'
        if not helper.is_file():raise RuntimeError('native PTY helper missing; rebuild with bash sim.sh VERSION hw test')
        self.closed=False;self._failure=None;self.process=None;self.channels=[]
        self.stderr=tempfile.TemporaryFile(mode='w+b')
        self.control,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        self.control.settimeout(3)
        try:
            for ch in range(4):
                master,anchor=os.openpty();self.channels.append(Channel(self,ch,master,anchor))
            descriptors=[child.fileno()]+[c.master for c in self.channels]
            self.process=subprocess.Popen([str(helper),*map(str,descriptors)],pass_fds=descriptors,
                                          stdout=subprocess.DEVNULL,stderr=self.stderr)
            child.close()
            assert self.request('PING')==b'OK','native motor server not ready'
        except BaseException:
            child.close();self.close();raise
    @property
    def error(self):
        if self._failure:return self._failure
        if self.process and self.process.poll() not in (None,0):
            self.stderr.seek(0)
            return f'native motor server exited {self.process.returncode}: '+self.stderr.read().decode(errors='replace')
        return None
    def request(self,text):
        if self.error:raise RuntimeError(self.error)
        self.control.sendall(text.encode())
        packet=self.control.recv(4096)
        if not packet:raise RuntimeError(self.error or 'native motor server control socket closed')
        return packet
    def stats(self):return json.loads(self.request('STATS'))
    def close(self):
        if self.closed:return
        try:
            if self.process and self.process.poll() is None:
                try:
                    assert self.request('QUIT')==b'OK';self.process.wait(timeout=2)
                except (OSError,RuntimeError,subprocess.TimeoutExpired,AssertionError) as e:
                    self._failure=f'native motor server shutdown failed: {e}'
                    self.process.kill();self.process.wait(timeout=2)
            self._failure=self.error
        finally:
            self.control.close()
            for c in self.channels:os.close(c.master);os.close(c.anchor)
            self.stderr.close();self.closed=True


class CodecTest(unittest.TestCase):
    def test_crc_table_matches_bitwise_reference(self):
        for length in (16,20):
            for seed in range(32):
                data=bytes((seed*17+i*29)&255 for i in range(length))
                value=0xffffffff
                for word, in struct.iter_unpack('<I',data):
                    value^=word
                    for _ in range(32):value=((value<<1)^(0x04c11db7 if value&0x80000000 else 0))&0xffffffff
                self.assertEqual(crc(data),value)


def rpc(path,text):
    with tempfile.TemporaryDirectory(prefix='r4c-') as temp:
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as s:
            s.settimeout(2);s.bind(str(Path(temp)/'s'));s.sendto(text.encode(),str(path));return s.recv(32768).decode()

class HardwareTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='r4-hw-');self.root=Path(self.temp.name)
        self.motors=MotorServer();self.addCleanup(self.motors.close);self.channels=self.motors.channels
        self.config=self.root/'hardware.conf';self.socket=self.root/'control.sock';self.log=self.root/'run.csv'
        self.data={line.split('=',1)[0]:line.split('=',1)[1] for line in
                   (PROJECT/'config_templates'/f'{VERSION.lower()}_hardware.conf.example').read_text().splitlines()
                   if line and not line.startswith('#')}
        for leg,bus in zip(('front_left','front_right','rear_left','rear_right'),self.channels):self.data['port_'+leg]=bus.path
        self.data.update(directions=','.join(map(str,SIGNS)),zero_rad=','.join(map(str,ZEROS)),
                         zero_valid='true',directions_valid='true',limits_valid='true',
                         enable_s='.08',home_s='.10',arrival_dwell_s='.03',support_blend_s='.05',support_gate_enabled='false')
        self.traj=self.root/'gait.csv';self.make_trajectory();self.data['trajectory']=str(self.traj);self.save();self.process=None
    def tearDown(self):
        if self.process and self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM);self.process.wait(timeout=4)
        if self.process and self.process.stdout:self.process.stdout.close()
        if hasattr(self,'output'):self.output.close()
        result=self._outcome.result
        # Python 3.10 feeds failures to TestResult after tearDown; newer
        # versions report them immediately. Cover both, including subtests.
        pending=getattr(self._outcome,'errors',())
        failed=any(info is not None for _,info in pending) or any(
            case is self or getattr(case,'_test_case',None) is self
            for case,_ in result.failures+result.errors)
        if failed:self.preserve_failure()
        self.motors.close()
        self.assertIsNone(self.motors.error)
        self.temp.cleanup()
    def preserve_failure(self):
        # Temporary configs/CSV/stdout used to disappear, hiding the abort
        # behind a missing RPC socket. Save the scenario only on failure.
        folder=BINARY.parent/'Testing'/(VERSION+'_failures')/(str(time.time_ns())+'_'+self._testMethodName)
        shutil.copytree(self.root,folder)
        try:diagnostics=self.motors.stats()
        except (OSError,RuntimeError,ValueError) as e:diagnostics={'native_server_error':str(e)}
        diagnostics['controller_exit_code']=self.process.poll() if self.process else None
        (folder/'fixture.json').write_text(json.dumps(diagnostics,indent=2))
        print('\n'+VERSION+' failed-test evidence='+str(folder),flush=True)
    def controller_output(self):
        path=self.root/'stdout.txt'
        text=path.read_text(errors='replace') if path.exists() else ''
        session=Path(str(self.log)+'.session.txt')
        if session.exists():text+='\n'+session.read_text(errors='replace')
        return text
    def rpc(self,text):
        try:return rpc(self.socket,text)
        except OSError as e:
            self.fail(f'controller RPC {text!r} failed: {e}\n'+self.controller_output())
    def save(self):self.config.write_text(''.join(k+'='+v+'\n' for k,v in self.data.items()))
    def make_trajectory(self):
        self.header=['t_s','phase','swing_leg']
        for suffix in ('_q_cmd_rad','_dq_cmd_rad_s','_tau_ff_nm'):
            for leg in ('front_left','front_right','rear_left','rear_right'):
                self.header += [f'{leg}_j{j}{suffix}' for j in range(1,5)]
        self.header += [leg+'_support' for leg in ('front_left','front_right','rear_left','rear_right')]
        with self.traj.open('w') as f:
            f.write('# im6014_r4_trajectory version='+VERSION+' schema=1 rate_hz=100 model_sha256='+hashlib.sha256(MODEL.read_bytes()).hexdigest()+'\n')
            writer=csv.writer(f);writer.writerow(self.header)
            for i in range(25):
                phase='startup' if i<5 else 'lift' if i<18 else 'done'
                q=[(.001*(j+1))*min(i/18,1) for j in range(16)]
                dq=[.001*(j+1)/.18 if 0<i<18 else 0 for j in range(16)]
                writer.writerow([i*.01,phase,2 if phase=='lift' else -1]+q+dq+[0]*16+[1,1,0 if phase=='lift' else 1,1])
    def cmd(self,action,*extra):return [str(BINARY),action,'--config',str(self.config),'--countdown','0',*extra]
    def start(self,action='home',timeout=6):
        self.output=(self.root/'stdout.txt').open('w')
        self.process=subprocess.Popen(self.cmd(action,'--socket',str(self.socket),'--log',str(self.log)),stdout=self.output,stderr=subprocess.STDOUT)
        self.wait_state('WAIT' if action=='home' else 'MOTION_HOLD' if action=='run' else 'CURRENT_HOLD',timeout)
    def wait_state(self,wanted,timeout=6):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if self.process.poll() is not None:
                self.output.flush();self.fail(self.controller_output())
            try:
                data=json.loads(rpc(self.socket,'status').split('\n',1)[1])
                if data['state']==wanted:return data
            except (OSError,ValueError,IndexError):pass
            time.sleep(.025)
        self.output.flush();self.fail('timeout '+wanted+'\n'+(self.root/'stdout.txt').read_text())
    def stop(self):
        self.assertTrue(self.rpc('stop').startswith('OK'))
        self.assertEqual(self.process.wait(timeout=3),0)
        self.output.close()
    def test_manual_release_is_additive_and_other_motor_pd_is_unchanged(self):
        self.start();pid=self.process.pid;config_before=self.config.read_bytes()
        self.assertTrue(self.rpc('release 1').startswith('OK manual_id=1'))
        first=self.wait_state('MANUAL_RELEASE')
        self.assertTrue(first['joint_release_supported']);self.assertEqual(first['released_joints'],[1]+[0]*15)
        self.assertTrue(self.rpc('release 2 4').startswith('OK manual_id=2'))
        time.sleep(.04);state=json.loads(self.rpc('status').split('\n',1)[1])
        self.assertEqual(state['released_joints'],[int(j in (0,1,3)) for j in range(16)])
        # Injection represents manual movement, including far outside old bounds.
        self.channels[0].q[IDS[0]]=ZEROS[0]+SIGNS[0]*20*math.pi/180
        time.sleep(.08);state=json.loads(self.rpc('status').split('\n',1)[1])
        self.assertAlmostEqual(state['q_deg'][0],20,delta=.01)
        self.assertTrue(all(abs(v)<1e-9 for j,v in enumerate(state['target_deg']) if j not in (0,1,3)))
        self.assertEqual(self.process.pid,pid);self.assertEqual(self.config.read_bytes(),config_before)
        self.assertEqual(state['foc_ready'],16);self.assertFalse(state['diagnostic_torque_mode'])
        self.assertTrue(self.rpc('run').startswith('ERR'));self.assertTrue(self.rpc('home').startswith('ERR'))
        self.assertTrue(self.rpc('hold').startswith('OK'))
        held=json.loads(self.rpc('status').split('\n',1)[1]);self.assertEqual(held['released_joints'],state['released_joints'])
        self.assertTrue(self.rpc('lock 1').startswith('OK'))
        time.sleep(1.1);state=json.loads(self.rpc('status').split('\n',1)[1])
        self.assertFalse(state['released_joints'][0]);self.assertTrue(state['released_joints'][1]);self.assertTrue(state['released_joints'][3])
        self.assertAlmostEqual(state['target_deg'][0],20,delta=.01)
        self.assertTrue(self.rpc('lock all').startswith('OK'));self.wait_state('MANUAL_HOLD')
        self.assertTrue(self.rpc('run').startswith('ERR'))
        # Fixture HOME is very short; return the injected test axis to the held
        # zero before HOME to keep this integration test below its normal budget.
        self.assertTrue(self.rpc('release 1').startswith('OK'));time.sleep(.03)
        self.channels[0].q[IDS[0]]=ZEROS[0];time.sleep(.03)
        self.assertTrue(self.rpc('lock all').startswith('OK'));self.wait_state('MANUAL_HOLD')
        self.assertTrue(self.rpc('home').startswith('OK'));self.wait_state('WAIT');self.stop()
        stance=list(map(float,self.data['stance_kp'].split(',')))
        with self.log.open() as stream:rows=[r for r in csv.DictReader(stream) if r['manual_diagnostic_active']=='1']
        self.assertTrue(rows)
        for row in rows:
            j=int(row['joint'])-1
            if row['joint_released']=='1':
                self.assertEqual(float(row['wire_tau_nm']),0.)
                self.assertEqual(float(row['wire_kp']),0.);self.assertEqual(float(row['wire_kd']),0.)
                self.assertEqual(float(row['tau_load_nm']),0.)
            elif row['joint_relocking']=='0':self.assertAlmostEqual(float(row['wire_kp']),stance[j])

    def test_manual_release_invalid_request_is_atomic_and_legacy_angle_is_retired(self):
        self.start();self.rpc('release 1');self.wait_state('MANUAL_RELEASE')
        before=json.loads(self.rpc('status').split('\n',1)[1])
        for text in ('release 2 17','release 2 2','release 1.5','release all','release '+' '.join(map(str,range(1,17))),
                     'joint 1 -60 5','lock 0','lock all 2'):
            self.assertTrue(self.rpc(text).startswith('ERR'),text)
        after=json.loads(self.rpc('status').split('\n',1)[1])
        self.assertEqual(after['joint_request_id'],before['joint_request_id'])
        self.assertEqual(after['released_joints'],before['released_joints'])
        self.channels[0].speed=.1;time.sleep(.04)
        self.assertTrue(self.rpc('lock 1').startswith('ERR'))
        self.channels[0].speed=0;time.sleep(.04)
        self.assertTrue(self.rpc('lock all').startswith('OK'));self.wait_state('MANUAL_HOLD');self.stop()

    def test_home_run_hold_continue_and_channel_identity(self):
        self.start();s=self.wait_state('WAIT');self.assertTrue(s['home_verified'])
        environment=dict(os.environ,IM6014_R4_SOCKET=str(self.socket))
        client=subprocess.run([sys.executable,str(PROJECT/'controllers/r4/service.py'),'run','--no-watch'],
                              env=environment,capture_output=True,text=True,timeout=4)
        self.assertEqual(client.returncode,0,client.stderr);self.assertIn('accepted',client.stdout)
        observe=subprocess.run([sys.executable,str(PROJECT/'controllers/r4/service.py'),'status'],
                               env=environment,capture_output=True,text=True,timeout=4)
        self.assertEqual(observe.returncode,0,observe.stderr);self.assertIn('FL4,FR4,RL4,RR4',observe.stdout)
        s=self.wait_state('MOTION_HOLD')
        self.assertTrue(s['motion_completed']);self.assertEqual(s['index'],24)
        counts=[len(b.frames) for b in self.channels];time.sleep(.1)
        self.assertTrue(all(len(b.frames)>n for b,n in zip(self.channels,counts)),'holding must continue sending')
        self.assertTrue(self.rpc('hold').startswith('OK'));self.wait_state('CURRENT_HOLD')
        self.assertTrue(self.rpc('home').startswith('OK'));self.wait_state('WAIT');self.stop()
        with self.log.open() as f:rows=list(csv.DictReader(f))
        self.assertEqual({int(r['joint']) for r in rows},set(range(1,17)))
        for ch in range(4):
            for motor in IDS[4*ch:4*ch+4]:
                frames=[f for f in self.channels[ch].frames if f[1]==motor and f[2]==1]
                self.assertTrue(frames)
                j=4*ch+IDS[4*ch:4*ch+4].index(motor)
                # Distinct per-axis target and calibration, including duplicate bus IDs.
                desired=ZEROS[j]+SIGNS[j]*.001*(j+1)
                self.assertTrue(any(abs(struct.unpack_from('<i',f[3],8)[0]*2*math.pi/(32768*RATIO)-desired)<.00003 for f in frames))
        csvrows=[r for r in rows if r['state']=='CSV' and r['joint']=='1']
        delivered=[int(r['source_index']) for r in csvrows]
        self.assertEqual(set(delivered),set(range(25)))
        self.assertTrue(all(b-a in (0,1) for a,b in zip(delivered,delivered[1:])))
    def test_bad_calibration_and_wrong_version_never_enable(self):
        for key,value in [('zero_valid','false'),('directions_valid','false'),('limits_valid','false'),('version',OTHER)]:
            saved=self.data[key];self.data[key]=value;self.save()
            out=subprocess.run(self.cmd('home'),capture_output=True,text=True);self.assertNotEqual(out.returncode,0)
            self.assertFalse(any(f[2]==1 for b in self.channels for f in b.frames))
            self.data[key]=saved
        self.save();self.traj.write_text(self.traj.read_text().replace('version='+VERSION,'version='+OTHER))
        out=subprocess.run(self.cmd('run'),capture_output=True,text=True);self.assertNotEqual(out.returncode,0)
        self.assertFalse(any(f[2]==1 for b in self.channels for f in b.frames))

    def test_antifold_eight_second_period_uses_same_backend(self):
        self.start();pid=self.process.pid;before=self.config.read_bytes();path=self.root/'antifold.csv'
        with path.open('w') as stream:
            stream.write('# im6014_r4_trajectory version=R4_2-1 schema=1 rate_hz=100 model_sha256='+hashlib.sha256(MODEL.read_bytes()).hexdigest()+'\n')
            writer=csv.writer(stream);writer.writerow(self.header)
            for i in range(1101):
                load=[1,1,1,1]
                if i==1100:phase='ANTIFOLD_C_COMPLETE_HOLD'
                elif i<300:phase='ANTIFOLD_C_HOME'
                else:
                    half,local=divmod(i-300,400);group='A' if half%2==0 else 'B'
                    phase='ANTIFOLD_C_'+('PRELOAD_' if local<50 else 'SWING_' if local<385 else 'LANDED_')+group
                    if 50<=local<385:
                        for leg in ((0,3) if group=='A' else (1,2)):load[leg]=0
                writer.writerow([i*.01,phase,-1]+[0]*48+load)
        self.assertTrue(self.rpc(f'run-gait R4_2-1 1 {path}').startswith('OK'))
        self.wait_state('CSV');state=self.wait_state('MOTION_HOLD',timeout=20)
        self.assertEqual(state['version'],'R4_2-1');self.assertEqual(state['completed_steps'],1)
        self.assertEqual(state['source_period_s'],8);self.assertTrue(state['antifold_c_supported'])
        self.assertEqual(self.process.pid,pid);self.assertEqual(self.config.read_bytes(),before)
        self.assertTrue(self.rpc('home').startswith('OK'));self.wait_state('WAIT');self.stop()

    def test_same_process_switches_both_gaits_and_homes_without_stop(self):
        self.start();pid=self.process.pid;before=self.config.read_bytes()
        other=self.root/'other_gait.csv'
        other.write_text(self.traj.read_text().replace('version='+VERSION,'version='+OTHER))
        self.assertTrue(self.rpc('run').startswith('OK'));self.wait_state('MOTION_HOLD')
        first=json.loads(self.rpc('status').split('\n',1)[1]);self.assertTrue(first['shared_r4_backend'])
        counts=[len(bus.frames) for bus in self.channels]
        for version,path in ((OTHER,other),(VERSION,self.traj)):
            self.assertTrue(self.rpc(f'run-gait {version} 0 {path}').startswith('OK'))
            s=self.wait_state('MOTION_HOLD');self.assertEqual(s['version'],version)
            self.assertEqual(self.process.pid,pid);self.assertEqual(s['config'],str(self.config))
            self.assertTrue(s['motion_completed']);self.assertFalse(s['request_error'])
            self.assertEqual(s['trajectory_path'],str(path))
        self.assertTrue(self.rpc('home').startswith('OK'));s=self.wait_state('WAIT')
        self.assertTrue(s['home_verified']);self.assertEqual(self.config.read_bytes(),before)
        for n,bus in zip(counts,self.channels):
            self.assertTrue(all(frame[2]==1 for frame in bus.frames[n:]),'gait switching and HOME must not STOP')
        s=json.loads(self.rpc('status').split('\n',1)[1])
        bias_before=s['load_nm'];time.sleep(.06)
        self.assertEqual(json.loads(self.rpc('status').split('\n',1)[1])['load_nm'],bias_before)
        self.stop()
        with self.log.open() as stream:rows=list(csv.DictReader(stream))
        self.assertEqual({r['gait'] for r in rows if r['state']=='CSV'},{'R4_1','R4_2'})

    def test_rejected_cross_gait_keeps_existing_support_and_configuration(self):
        self.start();before=self.config.read_bytes();counts=[len(bus.frames) for bus in self.channels]
        # A valid file with the wrong gait identity must fail off the motor thread.
        self.assertTrue(self.rpc(f'run-gait {OTHER} 0 {self.traj}').startswith('OK'))
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            s=json.loads(self.rpc('status').split('\n',1)[1])
            if s['request_error']:break
            time.sleep(.01)
        self.assertTrue(s['request_error']);self.assertEqual(s['version'],VERSION);self.assertEqual(s['state'],'WAIT')
        self.assertEqual(self.config.read_bytes(),before)
        for n,bus in zip(counts,self.channels):self.assertTrue(all(frame[2]==1 for frame in bus.frames[n:]))
        self.assertTrue(self.rpc('hold').startswith('OK'));self.wait_state('CURRENT_HOLD');self.stop()

    @unittest.skipUnless(VERSION=='R4_1','full two-gait client chain, once per shared executor')
    def test_uploaded_profile_client_switch_and_return_to_original_gait(self):
        self.start();before=self.config.read_bytes();pid=self.process.pid
        counts=[len(bus.frames) for bus in self.channels]
        environment=dict(os.environ,IM6014_R4_SOCKET=str(self.socket),IM6014_R4_VERSION='R4_2')
        tools=self.root/'blocked-compilers';tools.mkdir();compiler_marker=self.root/'compiler-was-called'
        for name in ('cmake','make','ninja','c++','g++'):
            tool=tools/name;tool.write_text('#!/bin/sh\necho unexpected-compiler >> "'+str(compiler_marker)+'"\nexit 91\n');tool.chmod(0o755)
        environment['PATH']=str(tools)+os.pathsep+environment['PATH']
        result=subprocess.run(['bash',str(PROJECT/'sim.sh'),'R4_2','hw','run','--cycles','2','--no-watch'],
                              env=environment,capture_output=True,text=True,timeout=15)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        s=self.wait_state('MOTION_HOLD',timeout=23)
        self.assertEqual((s['version'],s['requested_steps'],s['completed_steps']),('R4_2',2,2))
        self.assertEqual(s['step_unit'],'diagonal_cycles');self.assertEqual(s['index'],1700)
        self.assertTrue(any(abs(v)>1e-5 for v in s['load_nm']),'moving reference must have learned a nonzero load memory')
        unavailable=subprocess.run(['bash',str(PROJECT/'sim.sh'),'R4_1','hw','run','--steps','999983','--no-watch'],
                                   env=environment,capture_output=True,text=True,timeout=4)
        self.assertEqual(unavailable.returncode,1,unavailable.stdout+unavailable.stderr)
        self.assertIn('prepare-gaits',unavailable.stderr)
        self.assertEqual(self.wait_state('MOTION_HOLD')['version'],'R4_2','missing cache must not change the active gait')
        for command,wanted in (('status','MOTION_HOLD'),('hold','CURRENT_HOLD'),('home','WAIT')):
            result=subprocess.run(['bash',str(PROJECT/'sim.sh'),'R4','hw',command,'--no-watch'],
                                  env=environment,capture_output=True,text=True,timeout=4)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr);s=self.wait_state(wanted)
            self.assertEqual(s['version'],'R4_2','shared commands must preserve the active gait')
        self.assertTrue(s['home_verified']);self.assertTrue(any(abs(v)>1e-5 for v in s['load_nm']))
        result=subprocess.run(['bash',str(PROJECT/'sim.sh'),'R4_1','hw','run','--no-watch'],
                              env=environment,capture_output=True,text=True,timeout=4)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr);s=self.wait_state('MOTION_HOLD')
        self.assertEqual(s['version'],'R4_1');self.assertEqual(s['trajectory_path'],str(self.traj))
        self.assertEqual(self.process.pid,pid);self.assertEqual(self.config.read_bytes(),before)
        for n,bus in zip(counts,self.channels):self.assertTrue(all(frame[2]==1 for frame in bus.frames[n:]))
        result=subprocess.run(['bash',str(PROJECT/'sim.sh'),'R4','hw','stop'],
                              env=environment,capture_output=True,text=True,timeout=4)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.process.wait(timeout=4);self.assertEqual(self.process.returncode,0,self.controller_output())
        self.assertTrue(all(bus.frames[-1][2]==0 for bus in self.channels),'shared stop must release all four channels')
        self.assertFalse(compiler_marker.exists(),'runtime must never invoke a build tool')

    @unittest.skipUnless(VERSION=='R4_1','backward/forward share the existing R4 executor, test once')
    def test_backward_then_separate_forward_keeps_support_and_every_reference_sample(self):
        self.start();before=self.config.read_bytes();pid=self.process.pid
        counts=[len(bus.frames) for bus in self.channels]
        tools=self.root/'no-build';tools.mkdir();marker=self.root/'compiler-was-called'
        for name in ('cmake','make','ninja','c++','g++'):
            tool=tools/name;tool.write_text('#!/bin/sh\necho unexpected >> "'+str(marker)+'"\nexit 91\n');tool.chmod(0o755)
        environment=dict(os.environ,IM6014_R4_SOCKET=str(self.socket),PATH=str(tools)+os.pathsep+os.environ['PATH'])
        references=[]
        for action in ('back','run'):
            result=subprocess.run(['bash',str(PROJECT/'sim.sh'),'R4_2','hw',action,'--cycles','2','--no-watch'],
                                  env=environment,capture_output=True,text=True,timeout=4)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            s=self.wait_state('MOTION_HOLD',timeout=23)
            self.assertEqual((s['version'],s['requested_steps'],s['completed_steps']),('R4_2',2,2))
            self.assertEqual(s['index'],1700);self.assertTrue(s['motion_completed'])
            path=Path(s['trajectory_path']);references.append(path)
            self.assertEqual(path.name.startswith('backward'),action=='back')
            time.sleep(.1);held=self.wait_state('MOTION_HOLD')
            self.assertEqual(held['trajectory_path'],str(path),'completion must never chain to another profile')
            self.assertEqual(self.process.pid,pid)
        self.assertEqual(self.config.read_bytes(),before)
        result=subprocess.run(['bash',str(PROJECT/'sim.sh'),'R4','hw','home','--no-watch'],
                              env=environment,capture_output=True,text=True,timeout=4)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr);self.assertTrue(self.wait_state('WAIT')['home_verified'])
        for n,bus in zip(counts,self.channels):self.assertTrue(all(frame[2]==1 for frame in bus.frames[n:]))
        result=subprocess.run(['bash',str(PROJECT/'sim.sh'),'R4','hw','stop'],env=environment,capture_output=True,text=True,timeout=4)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr);self.assertEqual(self.process.wait(timeout=4),0)
        self.assertTrue(all(bus.frames[-1][2]==0 for bus in self.channels));self.assertFalse(marker.exists())
        with self.log.open() as stream:rows=list(csv.DictReader(stream))
        segments=[];previous=False
        for row in rows:
            moving=row['state']=='CSV'
            if moving and not previous:segments.append([])
            if moving:segments[-1].append(row)
            previous=moving
        self.assertEqual(len(segments),2)
        compared=0
        for segment,path in zip(segments,references):
            with path.open() as stream:
                stream.readline();expected=list(csv.DictReader(stream))
            names=[key.removesuffix('_q_cmd_rad') for key in expected[0] if key.endswith('_q_cmd_rad')]
            self.assertEqual(len(segment),len(expected)*16)
            for index,row in enumerate(segment):
                sample=index//16;joint=index%16
                self.assertEqual((int(row['source_index']),int(row['joint'])),(sample,joint+1))
                self.assertEqual(row['phase'],expected[sample]['phase'])
                for actual,suffix in (('q_ref_rad','_q_cmd_rad'),('dq_ref_rad_s','_dq_cmd_rad_s'),('tau_source_nm','_tau_ff_nm')):
                    self.assertAlmostEqual(float(row[actual]),float(expected[sample][names[joint]+suffix]),delta=1e-9);compared+=1
        self.assertEqual(compared,163296)
        print(f'Independent backward/forward: {compared} q/dq/tau scalars, same PID/config, continuous FOC, HOME/STOP passed; no compiler.',flush=True)
    def test_check_and_stationary_calibration(self):
        out=subprocess.run(self.cmd('check'),capture_output=True,text=True);self.assertEqual(out.returncode,0,out.stderr)
        out=subprocess.run(self.cmd('zero'),capture_output=True,text=True);self.assertEqual(out.returncode,0,out.stderr)
        self.assertTrue(Path(str(self.config)+'.before_zero').exists())
        values=dict(line.split('=',1) for line in self.config.read_text().splitlines())
        zero=list(map(float,values['zero_rad'].split(',')))
        self.assertEqual(len(zero),16)
        for j,v in enumerate(zero):self.assertAlmostEqual(v,ZEROS[j]+SIGNS[j]*.015,places=4)
        self.assertFalse(any(f[2]==1 for b in self.channels for f in b.frames))
    def test_crc_noise_resynchronization(self):
        for bus in self.channels:bus.noise=True
        self.start('hold');self.stop()
    def test_home_ignores_initial_angle_bounds_and_restores_them_after_verification(self):
        joint=9
        low=float(self.data['lower_deg'].split(',')[joint])*math.pi/180
        initial=low-1.056482*math.pi/180
        self.channels[2].q[IDS[joint]]=ZEROS[joint]+SIGNS[joint]*initial
        self.data['home_s']='.5';self.save()
        self.start('home')
        state=self.wait_state('WAIT')
        self.assertTrue(state['home_verified']);self.assertTrue(state['foc_confirmed'])
        self.assertFalse(state['home_angle_limits_disabled'])
        self.stop()
        with self.log.open() as stream:
            rows=[r for r in csv.DictReader(stream) if int(r['joint'])==joint+1]
        self.assertTrue(any(float(r['q_ref_rad'])<low for r in rows))
        refs=[float(r['q_ref_rad']) for r in rows]
        self.assertTrue(all(b>=a-1e-9 for a,b in zip(refs,refs[1:])))
        self.assertAlmostEqual(refs[-1],0,places=6)
        self.assertIn('HOME_RETURN angle_limits=disabled',self.controller_output())
    def test_standalone_run_and_hold_still_reject_out_of_range_initial_pose(self):
        self.data['joint_angle_limits_enabled']='true';self.save()
        joint=9
        low=float(self.data['lower_deg'].split(',')[joint])*math.pi/180
        self.channels[2].q[IDS[joint]]=ZEROS[joint]+SIGNS[joint]*(low-15*math.pi/180)
        for action in ('run','hold'):
            out=subprocess.run(self.cmd(action),capture_output=True,text=True,timeout=4)
            self.assertNotEqual(out.returncode,0)
            self.assertIn('startup feedback outside configured joint range',out.stderr)
            self.assertFalse(any(frame[2]==1 for bus in self.channels for frame in bus.frames))
    def test_default_unrestricted_j14_manual_angle_keeps_shared_support(self):
        self.data.pop('joint_angle_limits_enabled',None);self.save()
        self.start();pid=self.process.pid
        self.assertFalse(self.wait_state('WAIT')['joint_angle_limits_enabled'])
        self.assertTrue(self.rpc('release 14').startswith('OK'));self.wait_state('MANUAL_RELEASE')
        self.channels[3].q[IDS[13]]=ZEROS[13]+SIGNS[13]*120*math.pi/180
        time.sleep(.05);state=json.loads(self.rpc('status').split('\n',1)[1])
        self.assertAlmostEqual(state['q_deg'][13],120,delta=.01)
        self.assertFalse(state['joint_angle_limits_enabled']);self.assertEqual(self.process.pid,pid)
        self.assertTrue(all(abs(v)<1e-9 for i,v in enumerate(state['target_deg']) if i!=13))
        self.channels[3].q[IDS[13]]=ZEROS[13];time.sleep(.03)
        self.assertTrue(self.rpc('lock all').startswith('OK'));self.wait_state('MANUAL_HOLD')
        self.assertTrue(self.rpc('home').startswith('OK'));self.wait_state('WAIT');self.stop()
    def test_initial_stop_echo_can_return_home_and_keep_support(self):
        # Reproduce the board's valid STOP replies to its first FOC requests,
        # with channels changing mode independently. The last channel lags.
        for bus in self.channels:bus.fault='startup_stop'
        self.start('home')
        s=self.wait_state('WAIT')
        self.assertTrue(s['home_verified']);self.assertTrue(s['foc_confirmed'])
        self.assertEqual(s['foc_ready'],16)
        counts=[len(bus.frames) for bus in self.channels];time.sleep(.08)
        self.assertTrue(all(len(bus.frames)>n for bus,n in zip(self.channels,counts)))
        self.stop()
        with self.log.open() as stream:rows=list(csv.DictReader(stream))
        self.assertTrue(any(row['state']=='ENABLE' for row in rows))
        self.assertTrue(any(row['state']=='RETURN_HOME' for row in rows))
        self.assertIn('16轴FOC已确认',self.controller_output())
    def test_unconfirmed_foc_stops_before_any_return_home(self):
        self.data['enable_s']='.6';self.save()
        self.channels[3].fault='stuck_stop'
        out=subprocess.run(self.cmd('home','--log',str(self.log)),capture_output=True,text=True,timeout=4)
        self.assertNotEqual(out.returncode,0)
        self.assertIn('expected_mode=1 actual_mode=0',out.stderr)
        self.assertIn('stop_transition_allowed=0',out.stderr)
        self.assertNotIn('软使能完成',out.stdout)
        with self.log.open() as stream:rows=list(csv.DictReader(stream))
        self.assertTrue(rows);self.assertEqual({row['state'] for row in rows},{'ENABLE'})
        self.assertEqual(len({(row['joint'],row['q_ref_rad']) for row in rows}),16)
        for bus in self.channels:
            self.assertTrue(all(any(frame[1]==motor and frame[2]==0 for frame in bus.frames) for motor in bus.q))
    def test_confirmed_foc_cannot_fall_back_to_stop_during_enable(self):
        self.data['enable_s']='.6';self.save()
        self.output=(self.root/'stdout.txt').open('w')
        self.process=subprocess.Popen(self.cmd('home','--socket',str(self.socket),'--log',str(self.log)),
                                      stdout=self.output,stderr=subprocess.STDOUT)
        s=self.wait_state('ENABLE');self.assertTrue(s['foc_confirmed'])
        self.channels[2].fault='stuck_stop'
        self.assertNotEqual(self.process.wait(timeout=3),0);self.output.close()
        details=self.controller_output()
        self.assertIn('expected_mode=1 actual_mode=0',details)
        self.assertIn('stop_transition_allowed=0',details)
        for bus in self.channels:self.assertTrue(bus.frames[-1][2]==0)
    def test_stop_echo_does_not_hide_driver_error(self):
        self.channels[0].fault='stop_with_error'
        out=subprocess.run(self.cmd('home'),capture_output=True,text=True,timeout=4)
        self.assertNotEqual(out.returncode,0)
        self.assertIn('invalid [error]',out.stderr)
        self.assertIn('actual_mode=0 stop_transition_allowed=1',out.stderr)
        self.assertIn('error=0x1',out.stderr)
        for bus in self.channels:self.assertTrue(bus.frames[-1][2]==0)
    def test_other_modes_are_rejected_even_during_transition(self):
        self.channels[0].fault='invalid_mode'
        out=subprocess.run(self.cmd('home'),capture_output=True,text=True,timeout=4)
        self.assertNotEqual(out.returncode,0)
        self.assertIn('expected_mode=1 actual_mode=2',out.stderr)
        self.assertIn('stop_transition_allowed=1',out.stderr)
        for bus in self.channels:self.assertTrue(bus.frames[-1][2]==0)
    def test_startup_fault_stops_available_channels_before_support_is_armed(self):
        for fault in ('driver','id','drop'):
            with self.subTest(fault=fault):
                self.channels[2].fault=fault
                before=[len(b.frames) for b in self.channels]
                out=subprocess.run(self.cmd('hold'),capture_output=True,text=True,timeout=4)
                self.assertNotEqual(out.returncode,0,out.stdout)
                for ch,b in enumerate(self.channels):
                    later=b.frames[before[ch]:]
                    self.assertTrue(all(any(f[1]==motor and f[2]==0 for f in later) for motor in b.q))
                self.channels[2].fault=None
    def test_late_startup_feedback_refuses_to_arm(self):
        self.channels[2].fault='delay'
        out=subprocess.run(self.cmd('hold'),capture_output=True,text=True,timeout=4)
        self.assertNotEqual(out.returncode,0);self.assertIn('feedback timeout',out.stderr)
        for bus in self.channels:
            self.assertTrue(all(any(frame[1]==motor and frame[2]==0 for frame in bus.frames) for motor in bus.q))
    def test_runtime_drop_keeps_other_three_channels_and_never_auto_resumes(self):
        self.start('hold');pid=self.process.pid
        self.assertTrue(self.rpc('release 1').startswith('OK'))
        self.wait_state('MANUAL_RELEASE')
        counts=[len(bus.frames) for bus in self.channels]
        self.channels[2].fault='drop'
        held=self.wait_state('FAULT_HOLD')
        self.assertIsNone(self.process.poll());self.assertEqual(self.process.pid,pid)
        self.assertTrue(held['fault_hold']);self.assertFalse(held['ready'])
        self.assertEqual(held['channel_available'],[1,1,0,1])
        self.assertEqual(held['foc_ready'],12)
        self.assertEqual(held['released_joints'],[1]+[0]*15,'fault silently relocked a released axis')
        self.assertIn('timeout/CRC',held['fault_reason'])
        self.assertTrue(self.rpc('home').startswith('ERR'))
        self.assertTrue(self.rpc('run').startswith('ERR'))
        self.assertTrue(self.rpc('release 1').startswith('ERR'))
        self.assertTrue(self.rpc('hold').startswith('OK'))
        time.sleep(.15)
        for channel in (0,1,3):
            frames=self.channels[channel].frames[counts[channel]:]
            self.assertGreater(len(frames),4)
            self.assertTrue(all(frame[2]==1 for frame in frames),'healthy channel received STOP')
        self.channels[2].fault=None
        time.sleep(.08)
        still=json.loads(self.rpc('status').split('\n',1)[1])
        self.assertEqual(still['state'],'FAULT_HOLD')
        self.assertEqual(still['channel_available'],[1,1,0,1],'lost link auto re-enabled')
        self.stop()
    def test_runtime_scheduler_gap_does_not_request_global_stop(self):
        self.start('hold');counts=[len(bus.frames) for bus in self.channels]
        self.process.send_signal(signal.SIGSTOP)
        try:time.sleep(.08)
        finally:self.process.send_signal(signal.SIGCONT)
        held=self.wait_state('FAULT_HOLD')
        self.assertIsNone(self.process.poll());self.assertTrue(held['fault_hold'])
        self.assertGreaterEqual(held['fault_count'],1)
        for channel,bus in enumerate(self.channels):
            self.assertTrue(all(frame[2]==1 for frame in bus.frames[counts[channel]:]),'scheduler gap sent STOP')
        self.stop()
    def test_driver_fault_still_globally_stops_after_recoverable_fault_hold(self):
        self.start('hold');self.channels[2].fault='drop';self.wait_state('FAULT_HOLD')
        self.channels[1].fault='driver'
        self.assertNotEqual(self.process.wait(timeout=3),0)
        self.output.close()
        for channel in (0,1,3):self.assertEqual(self.channels[channel].frames[-1][2],0)
        self.assertIn('critical motor safety fault',self.controller_output())
    def test_parent_gil_contention_does_not_block_motor_replies(self):
        self.start('hold')
        previous=sys.getswitchinterval()
        def busy_parent():
            end=time.monotonic()+.2
            while time.monotonic()<end:pass
        try:
            sys.setswitchinterval(.02)
            worker=threading.Thread(target=busy_parent);worker.start();worker.join()
        finally:sys.setswitchinterval(previous)
        self.wait_state('CURRENT_HOLD');self.stop()
    def test_partial_open_and_stop_bypass_unrelated_bad_config(self):
        self.data['port_front_left']='/dev/does-not-exist-r4-test';self.save()
        out=subprocess.run(self.cmd('hold'),capture_output=True,text=True);self.assertNotEqual(out.returncode,0)
        for bus in self.channels[1:]:self.assertTrue(any(f[2]==0 for f in bus.frames))
        self.data['directions']='BAD';self.data['motor_ids']='BAD';self.data['unknown']='ignored only for STOP';self.save()
        before=[len(b.frames) for b in self.channels]
        out=subprocess.run(self.cmd('stop'),capture_output=True,text=True);self.assertEqual(out.returncode,2,out.stderr)
        for ch,bus in enumerate(self.channels[1:],1):self.assertTrue(len(bus.frames)>before[ch])
    def test_exclusive_ownership_and_alias_rejected(self):
        self.start('hold')
        counts=[len(b.frames) for b in self.channels]
        second=subprocess.run(self.cmd('home'),capture_output=True,text=True)
        self.assertNotEqual(second.returncode,0);self.assertIn('owned',second.stderr)
        self.wait_state('CURRENT_HOLD');self.stop()
        self.data['port_front_right']=self.channels[0].path;self.save()
        out=subprocess.run(self.cmd('home'),capture_output=True,text=True);self.assertNotEqual(out.returncode,0)
        self.assertIn('duplicate physical',out.stderr)
    def test_first_pose_still_verifies_and_signal_releases(self):
        self.start('run');self.wait_state('MOTION_HOLD')
        self.channels[2].follow=False
        # Displace a rear joint after completion; holding keeps learning load.
        motor=next(iter(self.channels[2].q));self.channels[2].q[motor]+=.02
        self.assertTrue(self.rpc('run').startswith('OK'))
        time.sleep(.4)
        s=json.loads(self.rpc('status').split('\n',1)[1]);self.assertIn(s['state'],('BRIDGE','VERIFY_START'))
        self.process.send_signal(signal.SIGTERM);self.assertEqual(self.process.wait(timeout=3),0);self.output.close()
        for bus in self.channels:self.assertTrue(bus.frames[-1][2]==0)
    def test_support_gate_timeout_keeps_support_and_does_not_send_lift(self):
        self.data.update(support_gate_enabled='true',support_gate_min_s='.05',support_gate_dwell_s='.03',
                         support_gate_timeout_s='.3',support_gate_error_deg='.1')
        self.save()
        with self.traj.open('w') as stream:
            stream.write('# im6014_r4_trajectory version='+VERSION+' schema=1 rate_hz=100 model_sha256='+hashlib.sha256(MODEL.read_bytes()).hexdigest()+'\n')
            writer=csv.writer(stream);writer.writerow(self.header)
            for i in range(80):
                swing=40<=i<60
                writer.writerow([i*.01,'lift' if swing else 'ready',0 if swing else -1]+
                                [0]*48+[0 if swing else 1,1,1,1])
        self.start()
        self.assertTrue(self.rpc('run').startswith('OK'));self.wait_state('CSV')
        self.channels[3].follow=False;self.channels[3].q[8]+=.01
        blocked=self.wait_state('SUPPORT_BLOCKED')
        self.assertFalse(blocked['ready']);self.assertFalse(blocked['motion_completed'])
        self.assertEqual(blocked['index'],39);self.assertEqual(blocked['source_samples_sent'],40)
        self.assertIn('support settling timeout',blocked['request_error'])
        counts=[len(bus.frames) for bus in self.channels];time.sleep(.08)
        self.assertTrue(all(len(bus.frames)>n for bus,n in zip(self.channels,counts)))
        self.assertTrue(all(bus.frames[-1][2]==1 for bus in self.channels))
        self.assertEqual(json.loads(self.rpc('status').split('\n',1)[1])['source_samples_sent'],40)
        self.stop()

    def test_motion_lag_does_not_wait_at_phases_or_scale_velocity(self):
        self.start()
        self.channels[3].follow=False
        self.assertTrue(self.rpc('run').startswith('OK'))
        self.wait_state('CSV')
        self.channels[3].q[8]+=.045
        s=self.wait_state('MOTION_HOLD',timeout=1.5)
        self.assertTrue(s['motion_completed']);self.assertEqual(s['index'],24)
        self.assertEqual(s['trajectory_timing'],'fixed_100hz')
        counts=[len(bus.frames) for bus in self.channels];time.sleep(.08)
        self.assertTrue(all(len(bus.frames)>n for bus,n in zip(self.channels,counts)))
        self.stop()
        with self.log.open() as f:actual=[r for r in csv.DictReader(f) if r['state']=='CSV']
        first_axis=[r for r in actual if r['joint']=='1']
        self.assertEqual([int(r['source_index']) for r in first_axis],list(range(25)))
        self.assertTrue(all(float(r['progress_scale'])==1 for r in actual))
        errors=[abs(float(r['q_ref_rad'])-float(r['model_q_rad'])) for r in actual]
        self.assertGreater(max(errors),2*math.pi/180)
        elapsed=float(first_axis[-1]['t_s'])-float(first_axis[0]['t_s'])
        self.assertLess(elapsed,.6,'joint lag must not stretch the 0.24s gait')
        with self.traj.open() as f:f.readline();source=list(csv.DictReader(f))
        for r in actual:
            j=int(r['joint'])-1;key=self.header[19+j]
            self.assertAlmostEqual(float(r['dq_ref_rad_s']),float(source[int(r['source_index'])][key]),places=10)
        # Indices 4/17 end phases with nonzero source velocity: it must be sent.
        for index in (4,17):
            row=next(r for r in actual if int(r['source_index'])==index and r['joint']=='16')
            self.assertGreater(abs(float(row['dq_ref_rad_s'])),0)
        print(f'{VERSION} lagged 25-sample gait: {elapsed:.3f}s, full speed, support continues',flush=True)
    @unittest.skipUnless(VERSION=='R4_1','R4_1 single-leg step option')
    def test_per_request_steps_load_without_release_and_bare_run_restores_default(self):
        self.start();config_before=self.config.read_bytes()
        # Two lift/touchdown events in a separate continuous plan.
        plan=self.root/'two_steps.csv'
        with self.traj.open() as f:identity=f.readline();base=list(csv.DictReader(f))
        with plan.open('w') as f:
            f.write(identity);writer=csv.DictWriter(f,fieldnames=self.header);writer.writeheader()
            for i in range(45):
                row=dict(base[min(i,24)]);row['t_s']=str(i*.01)
                row['phase']='startup' if i<5 else 'lift' if i<15 else 'touchdown' if i<20 else 'lift' if i<30 else 'touchdown' if i<35 else 'done'
                row['swing_leg']='0' if i<20 else '3' if i<35 else '-1'
                for key in self.header[19:35]:row[key]='0'
                writer.writerow(row)
        counts=[len(bus.frames) for bus in self.channels]
        self.assertTrue(self.rpc(f'run-file 2 {plan}').startswith('OK'))
        s=self.wait_state('MOTION_HOLD');self.assertEqual(s['requested_steps'],2)
        self.assertEqual(s['completed_steps'],2);self.assertEqual(s['index'],44)
        self.assertEqual(s['trajectory_path'],str(plan));self.assertFalse(s['request_error'])
        for n,bus in zip(counts,self.channels):self.assertTrue(all(frame[2]==1 for frame in bus.frames[n:]))
        self.assertEqual(self.config.read_bytes(),config_before)
        self.assertTrue(self.rpc('run').startswith('OK'))
        s=self.wait_state('MOTION_HOLD');self.assertEqual(s['index'],24)
        self.assertEqual(s['trajectory_path'],str(self.traj));self.assertEqual(s['requested_steps'],1)
        self.assertEqual(self.config.read_bytes(),config_before);self.stop()
        # A controller first launched with a per-request plan must likewise
        # retain the configured default for later bare run requests.
        self.output=(self.root/'stdout.txt').open('w')
        self.process=subprocess.Popen(self.cmd('run','--trajectory',str(plan),'--steps','2',
                                      '--socket',str(self.socket),'--log',str(self.log)),
                                      stdout=self.output,stderr=subprocess.STDOUT)
        s=self.wait_state('MOTION_HOLD');self.assertEqual(s['requested_steps'],2)
        self.assertTrue(self.rpc('run').startswith('OK'))
        s=self.wait_state('MOTION_HOLD');self.assertEqual(s['index'],24)
        self.assertEqual(s['trajectory_path'],str(self.traj));self.stop()
    @unittest.skipUnless(VERSION=='R4_1','R4_1 single-leg step option')
    def test_failed_step_plan_keeps_support_and_can_return_home(self):
        self.start();bad=self.root/'bad_steps.csv';bad.write_text('invalid trajectory\n')
        counts=[len(bus.frames) for bus in self.channels]
        self.assertTrue(self.rpc(f'run-file 20 {bad}').startswith('OK'))
        deadline=time.monotonic()+2;failed=None
        while time.monotonic()<deadline:
            s=json.loads(self.rpc('status').split('\n',1)[1])
            if s['request_error']:failed=s;break
            time.sleep(.01)
        self.assertIsNotNone(failed);self.assertEqual(failed['state'],'WAIT')
        for n,bus in zip(counts,self.channels):self.assertTrue(all(frame[2]==1 for frame in bus.frames[n:]))
        self.assertTrue(self.rpc('home').startswith('OK'));s=self.wait_state('WAIT')
        self.assertFalse(s['request_error']);self.stop()
    @unittest.skipUnless(VERSION=='R4_1','R4_1 single-leg step option')
    def test_slow_plan_loading_keeps_support_and_hold_cancels_pending_run(self):
        self.start();pipe=self.root/'slow_plan.csv';os.mkfifo(pipe)
        counts=[len(bus.frames) for bus in self.channels]
        self.assertTrue(self.rpc(f'run-file 1 {pipe}').startswith('OK'))
        self.wait_state('PREPARE_RUN');time.sleep(.12)
        self.assertTrue(all(len(bus.frames)>n for bus,n in zip(self.channels,counts)))
        self.assertTrue(self.rpc('hold').startswith('OK'));self.wait_state('CURRENT_HOLD')
        with pipe.open('w') as out:out.write(self.traj.read_text())
        time.sleep(.12);s=self.wait_state('CURRENT_HOLD')
        self.assertFalse(s['request_error'])
        for n,bus in zip(counts,self.channels):self.assertTrue(all(frame[2]==1 for frame in bus.frames[n:]))
        self.stop()
    def test_packaged_gait_executes_every_sample_once_at_full_speed(self):
        shutil.copyfile(PROJECT/'trajectories'/VERSION/'gait.csv',self.traj)
        with self.traj.open() as f:f.readline();source=list(csv.DictReader(f))
        expected=float(source[-1]['t_s'])
        self.start('run',timeout=expected+5)
        s=self.wait_state('MOTION_HOLD')
        self.assertTrue(s['motion_completed']);self.assertEqual(s['index'],len(source)-1)
        self.stop()
        with self.log.open() as f:actual=[r for r in csv.DictReader(f) if r['state']=='CSV']
        rows=[r for r in actual if r['joint']=='1']
        self.assertEqual([int(r['source_index']) for r in rows],list(range(len(source))))
        self.assertTrue(all(float(r['progress_scale'])==1 for r in actual))
        elapsed=float(rows[-1]['t_s'])-float(rows[0]['t_s'])
        self.assertGreaterEqual(elapsed,expected-.02)
        self.assertLess(elapsed,expected*1.15+.2)
        for r in actual:
            j=int(r['joint'])-1;src=source[int(r['source_index'])]
            for log_key,col in [('q_ref_rad',3+j),('dq_ref_rad_s',19+j),('tau_source_nm',35+j)]:
                self.assertAlmostEqual(float(r[log_key]),float(src[self.header[col]]),places=9)
        print(f'{VERSION} {len(source)} samples: design={expected:.2f}s actual={elapsed:.3f}s; q/dq/tau unchanged',flush=True)
    def test_zero_requires_stationary_and_budget_is_enforced(self):
        saved=self.config.read_text();self.channels[1].speed=.2
        out=subprocess.run(self.cmd('zero'),capture_output=True,text=True)
        self.assertNotEqual(out.returncode,0);self.assertEqual(self.config.read_text(),saved)
        self.channels[1].speed=0
        self.data['torque_budget_nm']=','.join(['.001']*16);self.save()
        out=subprocess.run(self.cmd('run'),capture_output=True,text=True,timeout=4)
        self.assertNotEqual(out.returncode,0);self.assertIn('torque budget',out.stderr)
        for bus in self.channels:self.assertTrue(bus.frames[-1][2]==0)
    def test_stop_confirmation_and_duplicate_local_id(self):
        out=subprocess.run(self.cmd('stop'),capture_output=True,text=True)
        self.assertEqual(out.returncode,0,out.stderr);self.assertIn('sixteen STOP states confirmed',out.stdout)
        self.data['motor_ids']='1,1,3,4,1,2,3,4,5,6,7,8,5,6,7,8';self.save()
        out=subprocess.run(self.cmd('home'),capture_output=True,text=True)
        self.assertNotEqual(out.returncode,0);self.assertIn('duplicate ID',out.stderr)
    def test_stop_confirmation_uses_assembly_map_with_broken_config_ids(self):
        self.data['motor_ids']='BAD';self.data['directions']='BAD';self.save()
        out=subprocess.run(self.cmd('stop'),capture_output=True,text=True,timeout=4)
        self.assertEqual(out.returncode,0,out.stderr)
        self.assertIn('sixteen STOP states confirmed',out.stdout)
        for bus in self.channels:
            self.assertTrue(all(any(frame[1]==motor and frame[2]==0 for frame in bus.frames) for motor in bus.q))
    def test_exported_full_round_integration(self):
        self.traj.unlink()
        export=[str(BINARY.parent/'r4_1_sim'),'--check-gait','--cycles','4'] if VERSION=='R4_1' else [str(BINARY.parent/'r4_2_export'),'--cycles','2']
        out=subprocess.run([*export,'--hardware-trajectory',str(self.traj)],capture_output=True,text=True,timeout=20)
        self.assertEqual(out.returncode,0,out.stderr)
        with self.traj.open() as f:
            identity=f.readline();rows=list(csv.DictReader(f))
        self.assertIn('version='+VERSION,identity);self.assertGreater(len(rows),100)
        self.assertEqual(len(rows[0]),55)
        self.assertTrue(all(abs(float(b['t_s'])-float(a['t_s'])-.01)<1e-6
                            for a,b in zip(rows,rows[1:])))
        if VERSION=='R4_1':
            lifts=[row['swing_leg'] for index,row in enumerate(rows)
                   if row['phase']=='lift' and (not index or rows[index-1]['phase']!='lift')]
            self.assertEqual(lifts,['0','3','1','2'])
            self.assertEqual(rows[-1]['phase'],'done')
        self.start('run',timeout=55)
        s=self.wait_state('MOTION_HOLD');self.assertEqual(s['index'],len(rows)-1);self.assertTrue(s['motion_completed'])
        self.stop()
        with self.log.open() as f:actual=list(csv.DictReader(f))
        indices=[int(r['source_index']) for r in actual if r['state']=='CSV' and r['joint']=='1']
        self.assertEqual(set(indices),set(range(len(rows))))
        self.assertTrue(all(y-x in (0,1) for x,y in zip(indices,indices[1:])))

if __name__=='__main__':unittest.main()
