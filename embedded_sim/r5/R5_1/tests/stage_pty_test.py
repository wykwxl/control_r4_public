# 功能与用途：自动化回归：检查R5单足的R5_1原生分段控制与假电机串口端到端流程，用于板端或隔离测试环境中的功能验证。
"""Four physical PTYs with native fake motors. Never opens a hardware port."""
import csv
import hashlib
import math
import importlib.util
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

BINARY=Path(sys.argv[1]).resolve();MODEL=Path(sys.argv[2]).resolve()
ROOT=Path(__file__).resolve().parents[4]
# Reuse the existing native responder and protocol codec. Its import consumes
# the same binary/model arguments; no old test classes are imported here.
spec=importlib.util.spec_from_file_location('r5_stage_motor_fixture',ROOT/'controllers/r4/tests/pty_test.py')
fixture=importlib.util.module_from_spec(spec);spec.loader.exec_module(fixture)
MODEL_SHA=hashlib.sha256(MODEL.read_bytes()).hexdigest()
LEGS=('front_left','front_right','rear_left','rear_right')
HEADER=['t_s','phase','swing_leg']+[f'{leg}_j{j}{suffix}' for suffix in
       ('_q_cmd_rad','_dq_cmd_rad_s','_tau_ff_nm') for leg in LEGS for j in range(1,5)]+[leg+'_support' for leg in LEGS]


class StartupTurnPTY(unittest.TestCase):
    def test_all_axis_check_and_rejection_before_foc(self):
        with tempfile.TemporaryDirectory(prefix='r5-turn-') as tmp:
            motors=fixture.MotorServer()
            self.addCleanup(motors.close)
            folder=Path(tmp)
            config=folder/'test.conf'
            values=dict(line.split('=',1) for line in (ROOT/'config_templates/r5_hardware.conf.example').read_text(encoding='utf-8').splitlines()
                        if line and not line.startswith('#') and '=' in line)
            for leg,ch in zip(LEGS,motors.channels):
                values['port_'+leg]=ch.path
            values.update(zero_valid='true',directions_valid='true',trajectory=str(folder/'unused.csv'),
                          directions=','.join(map(str,fixture.SIGNS)),zero_rad=','.join(map(str,fixture.ZEROS)))
            config.write_text(''.join(k+'='+v+'\n' for k,v in values.items()),encoding='utf-8')
            original=config.read_bytes()
            def invoke(action):
                return subprocess.run([str(BINARY),action,'--config',str(config),'--countdown','0',
                                       '--socket',str(folder/'servo.sock'),'--log',str(folder/'turn.csv')],
                                      cwd=folder,text=True,capture_output=True,timeout=6)
            caps=json.loads(subprocess.check_output([str(BINARY),'capabilities'],text=True))
            self.assertGreaterEqual(caps['r5_startup_turn_guard_revision'],3)
            self.assertEqual(caps['r5_startup_guard_axes'],16)
            self.assertEqual(caps['motor_estop_revision'],1)
            offsets=[-1,0,0,0,0,1,0,0,0,-1,-1,0,0,0,0,0]
            for j,offset in enumerate(offsets):
                if offset:
                    motors.channels[j//4].q[fixture.IDS[j]]=fixture.ZEROS[j]+offset*math.tau
            result=invoke('check')
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            line=next(x for x in result.stdout.splitlines() if x.startswith('R5_STARTUP_CHECK '))
            startup=json.loads(line.split(' ',1)[1])
            self.assertEqual(startup['turn_offsets'],offsets)
            self.assertEqual(len(startup['start_model_deg']),16)
            self.assertLess(max(map(abs,startup['start_model_deg'])),1)
            # J16 is evaluated last. A failure must leave every channel STOP-only.
            motors.channels[3].q[fixture.IDS[15]]=fixture.ZEROS[15]+math.pi
            for action in ('check','home','hold'):
                with self.subTest(action=action):
                    result=invoke(action)
                    self.assertNotEqual(result.returncode,0)
                    self.assertIn('R5_STARTUP_REJECTED J16/',result.stdout+result.stderr)
                    for ch in motors.channels:
                        self.assertTrue(ch.frames)
                        self.assertTrue(all(frame[2]==0 for frame in ch.frames))
                    self.assertEqual(config.read_bytes(),original)
                    self.assertFalse((folder/'turn.csv').exists())


class StagePTY(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='r5-stage-');self.root=Path(self.temp.name)
        self.motors=fixture.MotorServer();self.channels=self.motors.channels
        self.addCleanup(self.motors.close);self.addCleanup(self.temp.cleanup)
        self.config=self.root/'hardware.conf';self.socket=self.root/'servo.sock';self.log=self.root/'run.csv'
        values=dict(line.split('=',1) for line in (ROOT/'config_templates/r5_hardware.conf.example').read_text(encoding='utf-8').splitlines()
                    if line and not line.startswith('#') and '=' in line)
        for leg,ch in zip(LEGS,self.channels):values['port_'+leg]=ch.path
        idle=self.root/'idle.csv';self.write(idle,[('HOME_REFERENCE',-1)] ,'R5_2-1')
        # Match the reused native motors' synthetic calibration, only in this
        # temporary PTY config. Never copy these values to runtime/R5.
        values.update(version='R5_2-1',trajectory=str(idle),directions=','.join(map(str,fixture.SIGNS)),zero_rad=','.join(map(str,fixture.ZEROS)),
                      zero_valid='true',directions_valid='true',enable_s='.08',home_s='.10',arrival_dwell_s='.03',
                      support_blend_s='.05',support_gate_min_s='.05',support_gate_dwell_s='.03',support_gate_timeout_s='.5',
                      support_gate_error_deg=str(getattr(self,'support_error_deg',.5)),
                      integral_support_settle_s='0',support_gate_enabled='true')
        values.update(getattr(self, 'turn30_test_settings', {}))
        self.config.write_text(''.join(k+'='+v+'\n' for k,v in values.items()),encoding='utf-8')
        self.output=(self.root/'stdout.txt').open('w',encoding='utf-8')
        self.process=subprocess.Popen([str(BINARY),'home','--config',str(self.config),'--countdown','0',
                                       '--socket',str(self.socket),'--log',str(self.log)],stdout=self.output,stderr=subprocess.STDOUT)
        self.addCleanup(self.finish_process)
        self.wait(lambda s:s['state']=='WAIT')

    def tearDown(self):
        self.assertIsNone(self.motors.error)

    def finish_process(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
            try:self.process.wait(timeout=4)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait(timeout=4)
        self.output.close();self.motors.close()
        # Preserve diagnostics when a contract fails; never silently discard evidence.
        result=self._outcome.result
        failed=any(case is self or getattr(case,'_test_case',None) is self for case,_ in result.failures+result.errors)
        failed=failed or any(info is not None for _,info in getattr(self._outcome,'errors',()))
        if failed or self.process.returncode not in (0,None):
            folder=BINARY.parent/'Testing'/('r5_stage_'+str(time.time_ns()))
            import shutil
            shutil.copytree(self.root,folder);print('R5 stage evidence: '+str(folder),flush=True)

    def rpc(self,text):return fixture.rpc(self.socket,text)
    def status(self):return json.loads(self.rpc('status').split('\n',1)[1])
    def wait(self,predicate,timeout=8):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if self.process.poll() is not None:
                self.output.flush();self.fail((self.root/'stdout.txt').read_text(encoding='utf-8',errors='replace'))
            try:
                state=self.status()
                if predicate(state):return state
            except (OSError,ValueError,IndexError):pass
            time.sleep(.02)
        self.output.flush();self.fail('stage timeout\n'+(self.root/'stdout.txt').read_text(encoding='utf-8',errors='replace'))

    def write(self,path,groups,version='R5_1'):
        with path.open('w',encoding='utf-8',newline='') as stream:
            stream.write(f'# im6014_r4_trajectory version={version} schema=1 rate_hz=100 model_sha256={MODEL_SHA}\n')
            writer=csv.writer(stream);writer.writerow(HEADER);tick=0
            for phase,leg in groups:
                for _ in range(4):
                    swing=phase in ('lift','travel','lower','touchdown')
                    writer.writerow([tick*.01,phase,leg]+[0]*48+([0 if l==leg else 1 for l in range(4)] if swing else [1]*4));tick+=1

    def begin(self,count=1):
        groups=[('startup',-1),('settle',-1),('R5_STAGE_READY',-1)]
        for n in range(count):
            leg=(0,3,1,2)[n%4]
            groups += [('body_shift',-1),('body_settle',-1),('R5_STAGE_BEFORE_LIFT',leg),('lift',leg),('travel',leg),
                       ('lower',leg),('touchdown',leg),('R5_STAGE_LANDING_SETTLE',leg),('R5_STAGE_LANDED',leg)]
        groups += [('done',-1)]
        self.path=self.root/'stages.csv';self.write(self.path,groups)
        self.assertTrue(self.rpc(f'stage-start {count} {self.path}').startswith('OK'))
        return self.wait(lambda s:s.get('stage_kind')=='ready_for_body' and s.get('stage_ready'))

    @staticmethod
    def permit(state):return f"stage-next {state['stage_session']} {state['stage_run']} {state['stage_gate']}"

    def test_control_sample_preserves_command_inputs_and_nonzero_velocity_term(self):
        self.begin()
        self.channels[0].speed=.1
        state=self.wait(lambda s:s.get('control_sample') is not None and
                        abs(s['control_sample']['model_dq_rad_s'][0])>.05)
        sample=state['control_sample']
        self.assertEqual(sample['revision'],1)
        self.assertEqual(sample['source_index'],state['index'])
        self.assertEqual(sample['stage_run'],state['stage_run'])
        self.assertEqual(sample['stage_gate'],state['stage_gate'])
        for key in ('model_q_rad','q_ref_rad','model_dq_rad_s','dq_ref_rad_s','kp','kd',
                    'p_nm','d_nm','tau_load_nm','tau_source_nm','predicted_nm','feedback_fresh'):
            self.assertEqual(len(sample[key]),16,key)
        for j in range(16):
            self.assertAlmostEqual(sample['kp'][j],state['wire_kp'][j],places=8)
            self.assertAlmostEqual(sample['kd'][j],state['wire_kd'][j],places=8)
            self.assertAlmostEqual(sample['p_nm'][j],
                                   sample['kp'][j]*(sample['q_ref_rad'][j]-sample['model_q_rad'][j]),places=8)
            self.assertAlmostEqual(sample['d_nm'][j],
                                   sample['kd'][j]*(sample['dq_ref_rad_s'][j]-sample['model_dq_rad_s'][j]),places=8)
            self.assertAlmostEqual(sample['predicted_nm'][j],sample['p_nm'][j]+sample['d_nm'][j]+
                                   sample['tau_load_nm'][j]+sample['tau_source_nm'][j],places=8)
            self.assertEqual(sample['feedback_fresh'][j],1)
        self.assertLess(sample['d_nm'][0],-.001)
        self.assertEqual(sample['dq_ref_rad_s'],[0.]*16)
        self.channels[0].speed=0

    def test_wait_continue_duplicate_finite_count_and_no_automatic_next_leg(self):
        state=self.begin(2);index=state['index'];samples=state['source_samples_sent']
        counts=[len(ch.frames) for ch in self.channels]
        time.sleep(.20);held=self.status()
        self.assertEqual(held['index'],index);self.assertEqual(held['source_samples_sent'],samples)
        self.assertTrue(all(k>0 for k in held['wire_kp']))
        for ch,n in zip(self.channels,counts):self.assertTrue(all(f[2]==1 for f in ch.frames[n:]))
        for kind in ('body_done_before_lift','landed_before_body','body_done_before_lift'):
            old=self.permit(state);self.assertTrue(self.rpc(old).startswith('OK'))
            self.assertTrue(self.rpc(old).startswith('ERR'),'duplicate accepted')
            gate=state['stage_gate'];state=self.wait(lambda s:s.get('stage_gate',0)>gate and s.get('stage_ready'))
            self.assertEqual(state['stage_kind'],kind)
        self.assertEqual(state['stage_next_leg'],3)
        self.assertTrue(self.rpc(self.permit(state)).startswith('OK'))
        end=self.wait(lambda s:s['state']=='STAGE_COMPLETE')
        self.assertEqual(end['completed_steps'],2);self.assertEqual(end['source_samples_sent'],end['samples'])
        self.assertFalse(end['stage_active']);self.assertTrue(self.rpc(self.permit(end)).startswith('ERR'))

    def test_wrong_session_unready_and_cancelled_permits_never_move(self):
        state=self.begin();index=state['index']
        self.channels[0].speed=.1
        self.wait(lambda s:not s.get('stage_ready'))
        self.assertTrue(self.rpc(self.permit(state)).startswith('ERR'))
        self.channels[0].speed=0
        self.wait(lambda s:s.get('stage_ready'))
        self.assertTrue(self.rpc(f"stage-next wrong {state['stage_run']} {state['stage_gate']}").startswith('ERR'))
        self.assertTrue(self.rpc('home').startswith('ERR'))
        self.assertEqual(self.status()['index'],index)
        self.assertTrue(self.rpc('hold').startswith('OK'))
        cancelled=self.status();self.assertTrue(cancelled['stage_cancelled']);self.assertEqual(cancelled['state'],'CURRENT_HOLD')
        self.assertTrue(self.rpc(self.permit(state)).startswith('ERR'))
        time.sleep(.15);self.assertEqual(self.status()['index'],index)

    def test_runtime_loss_cancels_continuation_and_keeps_healthy_channels(self):
        state=self.begin();counts=[len(ch.frames) for ch in self.channels]
        self.channels[0].fault='drop'
        held=self.wait(lambda s:s.get('fault_hold'))
        self.assertTrue(held['stage_cancelled']);self.assertFalse(held['stage_ready'])
        self.assertTrue(self.rpc(self.permit(state)).startswith('ERR'))
        time.sleep(.15)
        for ch,n in zip(self.channels[1:],counts[1:]):
            self.assertGreater(len(ch.frames),n);self.assertTrue(all(f[2]==1 for f in ch.frames[n:]))

    def test_staged_file_cannot_bypass_waits_through_ordinary_run(self):
        self.begin();self.assertTrue(self.rpc('hold').startswith('OK'))
        direct=subprocess.run([str(BINARY),'run','--config',str(self.config),'--gait','R5_1',
                               '--trajectory',str(self.path),'--countdown','0'],capture_output=True,text=True,timeout=4)
        self.assertNotEqual(direct.returncode,0)
        self.assertIn('explicit stage-start',direct.stderr)
        self.assertTrue(self.rpc('home').startswith('OK'));self.wait(lambda s:s['state']=='WAIT')
        self.assertTrue(self.rpc(f'run-gait R5_1 1 {self.path}').startswith('OK'))
        state=self.wait(lambda s:s['state']=='WAIT' and bool(s.get('request_error')))
        self.assertIn('explicit stage-start',state['request_error'])
        self.assertEqual(state['source_samples_sent'],0)

    def test_motor_stop_datagram_while_staged(self):
        # No real service, real latch or hardware. Same one-way datagram as
        # the software stop, addressed only to the fixture's private socket.
        import socket
        self.assertEqual(self.status()['motor_estop_revision'],1)
        self.begin()
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as client:
            client.sendto(b'stop',str(self.socket))
        self.process.wait(timeout=5)
        self.assertEqual(self.process.returncode,0)
        for channel in self.channels:
            self.assertEqual(channel.frames[-1][2],0)

    def test_live_non_j6_turn_jump_triggers_global_stop(self):
        status=self.status()['startup_encoder_turn']
        self.assertEqual(status['axis_count'],16)
        self.assertEqual(status['turn_offsets'],[0]*16)
        ch=self.channels[2]
        ch.follow=False
        ch.q[7]=fixture.ZEROS[10]-math.tau
        self.process.wait(timeout=5)
        self.assertNotEqual(self.process.returncode,0)
        summary=Path(str(self.log)+'.session.txt').read_text(encoding='utf-8')
        self.assertIn('abort_reason=J11/rear_left_j3/CH3/ID7: encoder turn jumped',summary)
        for channel in self.channels:
            self.assertEqual(channel.frames[-1][2],0)

    def test_serious_driver_fault_still_stops_all_channels(self):
        self.begin();self.channels[0].fault='driver'
        self.process.wait(timeout=5)
        self.assertNotEqual(self.process.returncode,0)
        for ch in self.channels:self.assertEqual(ch.frames[-1][2],0)


if __name__=='__main__':unittest.main()
