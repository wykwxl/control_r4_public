# 功能与用途：自动化回归：检查联合控制的四腿人工交接与吸盘状态机完整流程，用于板端或隔离测试环境中的功能验证。
"""Full four-foot handoffs using fake encoders and the real suction state machine."""
import copy
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
import uuid

from fixture import Rig, board
from test_manual_sequence import ScriptedOperator
from test_unix import LocalServers
from coordination import job
from coordination.manual_control import ManualStaged, OperatorGate, manual_program, request_advance
from coordination.pid_capture import (PID_BASELINE, PID_DEFAULT_VARIANT, PID_FRONT_BIAS_VARIANT,
                                      PID_J2_BIAS_VARIANT, PID_J6_BIAS_VARIANT, PID_KP_VARIANT, PID_THREE_LEG_VARIANT)
from coordination.sequence import IDS, STAGED_LEG_ORDER, Interlock


class FourLegRig(Rig):
    def __init__(self):
        super().__init__()
        old=self.plan
        self.plan=board.StagedPlan(old.path,old.sha,(10,20,30,40,50,60,70,80,100),101,
                                  old.dwell,old.error_deg,old.speed_deg_s,old.settle_timeout,
                                  old.geometry,old.motor_config_sha,steps=4)

    def motor_status(self):
        m=self.m
        if m['stage_active'] and not m['stage_waiting'] and self.t-self.entered>=.65:
            gate=m['stage_gate']+1
            complete=gate==9
            count=(gate-1)//2
            if gate==1:
                kind,phase,leg,next_leg='ready_for_body','R5_STAGE_READY',-1,0
            elif complete:
                kind,phase,leg,next_leg='complete','done',-1,-1
            elif gate%2==0:
                leg=STAGED_LEG_ORDER[gate//2-1]
                kind,phase,next_leg='body_done_before_lift','R5_STAGE_BEFORE_LIFT',leg
            else:
                kind,phase,leg,next_leg='landed_before_body','R5_STAGE_LANDED',STAGED_LEG_ORDER[count-1],STAGED_LEG_ORDER[count]
            m.update(state='STAGE_COMPLETE' if complete else 'STAGE_WAIT',stage_gate=gate,stage_kind=kind,
                     source_phase=phase,index=self.plan.indices[gate-1],stage_next_leg=next_leg,stage_leg=leg,
                     stage_active=not complete,stage_waiting=not complete,motion_completed=complete,
                     completed_steps=count,source_samples_sent=self.plan.indices[gate-1]+1)
            self.entered=self.t
        if m['stage_waiting']:
            m.update(gate_reason='stable_dwell',gate_stable_s=self.t-self.entered,stage_ready=self.t-self.entered>=.5)
        return copy.deepcopy(m)

    def motor_action(self, command):
        m=self.m
        self.motion.append(command)
        if command=='hold':
            m.update(state='CURRENT_HOLD',stage_active=False,stage_waiting=False,stage_ready=False,stage_cancelled=True)
        elif command.startswith(('stage-start 4 ', 'stage-start-pid70 ')) and m['state']=='WAIT':
            action,selection,path=command.split(' ',2)
            if path!=self.plan.path:
                assert Path(path).parent==self.private_cache
                assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==self.plan.sha
            m.update(state='BRIDGE',ready=False,home_verified=False,version='R5_1',trajectory_path=path,
                     stage_active=True,stage_mode=True,stage_run=m['stage_run']+1,requested_steps=4,samples=self.plan.rows,
                     stage_pid70_trial=selection if action=='stage-start-pid70' else PID_BASELINE)
        elif command==f"stage-next {m['stage_session']} {m['stage_run']} {m['stage_gate']}" and m['stage_ready']:
            body=m['stage_gate']%2==1
            m.update(state='CSV',stage_waiting=False,stage_ready=False,
                     source_phase='body_shift' if body else 'lift',
                     stage_leg=-1 if body else STAGED_LEG_ORDER[m['stage_gate']//2-1])
        else:
            raise RuntimeError('four-leg fixture rejected '+command)
        self.entered=self.t
        return 'OK fixture'


class ManualFourLegs(unittest.TestCase):
    def make(self, rig, operator, observe=None, *, pid_variant=None):
        return ManualStaged(rig,rig.plan,rig.anchor(),rig.policy.values,observe or rig.observe,lambda:None,
                            operator=operator,clock=rig.clock,sleep=rig.sleep,pid_variant=pid_variant)

    def test_left_rear_trial_sequences_six_steps_and_only_vents_cup_16(self):
        class LeftRearRig(Rig):
            def motor_status(self):
                state = super().motor_status()
                if state.get('stage_left_rear'):
                    for field in ('stage_leg','stage_next_leg'):
                        if state[field]==0:
                            state[field]=2
                return state

            def motor_action(self, command):
                if command.startswith('stage-start-left-rear '):
                    reply = super().motor_action('stage-start 1 '+command.split(' ',1)[1])
                    self.motion[-1] = command
                    self.m['stage_left_rear'] = True
                    return reply
                return super().motor_action(command)

        rig, operator = LeftRearRig(), ScriptedOperator()
        original = rig.plan
        rig.plan = board.StagedPlan(original.path,original.sha,original.indices,original.rows,
                                   original.dwell,original.error_deg,original.speed_deg_s,original.settle_timeout,
                                   original.geometry,lift70=True,left_rear=True)
        self.make(rig,operator).run()
        self.assertEqual(operator.completed_steps,list(range(6)))
        self.assertEqual(rig.motion,['stage-start-left-rear '+rig.plan.path,
                                     'stage-next fixture-motor 5 1','stage-next fixture-motor 5 2'])
        self.assertEqual(rig.air,[('prepare',[4,8,12,16]),('release',[16]),('attach',[16])])
        program = manual_program(1,left_rear=True)
        self.assertEqual([(step['native_leg'],step['cup_id']) for step in program[2:]],[(2,16)]*4)

    def test_full_round_has_eighteen_buttons_nine_motor_commands_and_nine_suction_requests(self):
        rig,operator=FourLegRig(),ScriptedOperator()
        self.make(rig,operator).run()
        self.assertEqual(operator.steps,list(range(18)))
        self.assertEqual(operator.completed_steps,list(range(18)))
        self.assertEqual(rig.motion,['stage-start 4 '+rig.plan.path]+
                         [f'stage-next fixture-motor 5 {gate}' for gate in range(1,9)])
        expected=[('prepare',list(IDS))]
        for sid in IDS:expected += [('release',[sid]),('attach',[sid])]
        self.assertEqual(rig.air,expected)
        self.assertEqual([r[2] for r in operator.boundaries],[0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9])
        self.assertEqual(rig.m['completed_steps'],4)
        self.assertEqual(rig.m['source_samples_sent'],rig.plan.rows)
        self.assertEqual(rig.relay.coils,[True]*4+[False]*4)
        self.assertEqual(rig.phases[-1],'COMPLETE')

    def test_pid_variants_use_distinct_native_starts_and_the_same_eighteen_steps(self):
        for variant, command in ((PID_BASELINE, 'stage-start 4'),
                                 (PID_DEFAULT_VARIANT, 'stage-start-pid70 three_leg_bias35'),
                                 (PID_THREE_LEG_VARIANT, 'stage-start-pid70 three_leg_bias'),
                                 (PID_FRONT_BIAS_VARIANT, 'stage-start-pid70 front_bias75'),
                                 (PID_J2_BIAS_VARIANT, 'stage-start-pid70 j2_bias75'),
                                 (PID_J6_BIAS_VARIANT, 'stage-start-pid70 j6_bias75'),
                                 (PID_KP_VARIANT, 'stage-start-pid70 j6_kp28')):
            with self.subTest(variant=variant):
                rig,operator=FourLegRig(),ScriptedOperator()
                rig.plan=replace(rig.plan,lift70=True,lift_joint_peaks_deg=(69.5,)*4)
                self.make(rig,operator,pid_variant=variant).run()
                self.assertEqual(rig.motion[0],f'{command} {rig.plan.path}')
                self.assertEqual(rig.m['stage_pid70_trial'],variant)
                self.assertEqual(operator.completed_steps,list(range(18)))
                self.assertEqual(len(rig.air),9)

    def test_auto_relay_preserves_all_steps_and_requires_thirteen_operator_releases(self):
        rig = FourLegRig()
        manual_steps = []
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            journal = job.Journal(directory, dict(job=uuid.uuid4().hex, mode='manual_four_legs', steps=4,
                                                  auto_advance=True, phase='STARTING', active=True,
                                                  log=str(directory/'events.jsonl')))
            gate = OperatorGate(journal, rig.clock)

            def confirm_ready_step():
                current = journal.state['manual']
                if not current['ready']:
                    return False
                self.assertFalse(current['automatic'])
                self.assertTrue(current['human_confirmation'])
                request = dict(action='advance', job=journal.state['job'], step=current['step'],
                               offer=current['offer'], request_id=uuid.uuid4().hex, sent_at=rig.clock())
                self.assertTrue(gate.handle(request)['accepted'])
                manual_steps.append(request['step'])
                return True

            with patch.object(gate, 'service_pending', side_effect=confirm_ready_step):
                self.make(rig, gate).run()

        automatic_steps = [0, 2, 6, 10, 14]
        self.assertEqual([row['step'] for row in gate.history], list(range(18)))
        self.assertEqual([row['step'] for row in gate.history if row['advance_source']=='automatic'], automatic_steps)
        self.assertEqual(manual_steps, [step for step in range(18) if step not in automatic_steps])
        for step in manual_steps:
            self.assertIs(gate.history[step]['operator_confirmation']['measured'], False)
        self.assertEqual(rig.motion, ['stage-start 4 '+rig.plan.path]+
                         [f'stage-next fixture-motor 5 {number}' for number in range(1, 9)])
        self.assertEqual(rig.air, [('prepare', list(IDS))]+
                         [(command, [sid]) for sid in IDS for command in ('release', 'attach')])
        self.assertEqual(rig.phases[-1], 'COMPLETE')

    def test_every_suction_command_matches_native_leg_and_gate_before_any_write(self):
        rig,operator=FourLegRig(),ScriptedOperator()
        releases=[];attachments=[]
        def observe(phase,m,g,action):
            rig.observe(phase,m,g,action)
            if phase=='SEND_RELEASE':
                releases.append((m['stage_gate'],m['stage_leg'],action['ids'][0],g['stage']['body_ready']))
            if phase=='SEND_ATTACH':attachments.append((m['stage_gate'],m['completed_steps'],action['ids'][0]))
        self.make(rig,operator,observe).run()
        self.assertEqual(releases,[(2,0,4,True),(4,3,8,True),(6,1,12,True),(8,2,16,True)])
        self.assertEqual(attachments,[(3,1,4),(5,2,8),(7,3,12),(9,4,16)])

    def test_foot_valves_and_all_support_pumps_are_correct_at_all_eighteen_pauses(self):
        rig,operator=FourLegRig(),ScriptedOperator(delay=.4)
        self.make(rig,operator).run()
        rows=operator.boundaries
        self.assertEqual(rows[0][4],(False,)*8);self.assertEqual(rows[1][4],(False,)*8)
        for i in range(4):
            base=2+4*i
            self.assertEqual(rows[base][4],(True,)*4+(False,)*4)
            self.assertEqual(rows[base+1][4],(True,)*4+(False,)*4)
            vent=[True]*4+[False]*4;vent[i]=False;vent[i+4]=True
            self.assertEqual(rows[base+2][4],tuple(vent))
            self.assertEqual(rows[base+3][4],tuple(vent))

    def test_previous_foot_must_reseal_before_next_body_or_next_release(self):
        rig=FourLegRig()
        original=rig.gas_action
        def unsealed(command,ids,*args):
            result=original(command,ids,*args)
            if command=='attach' and ids==[4]:rig.pressure_override[4]=0.
            return result
        with patch.object(rig,'gas_action',side_effect=unsealed),self.assertRaises(Interlock):
            self.make(rig,ScriptedOperator()).run()
        self.assertNotIn('stage-next fixture-motor 5 3',rig.motion)
        self.assertNotIn(('release',[8]),rig.air)

    def test_wrong_native_leg_before_second_release_is_rejected(self):
        rig=FourLegRig()
        original=rig.motor_status
        def wrong():
            m=original()
            if m['stage_gate']==4:m['stage_leg']=1
            return m
        with patch.object(rig,'motor_status',side_effect=wrong),self.assertRaises(Interlock):
            self.make(rig,ScriptedOperator()).run()
        self.assertEqual([ids for command,ids in rig.air if command=='release'],[[4]])

    def test_wrong_suction_id_is_rejected_before_even_reading_the_motor(self):
        rig=FourLegRig()
        control=self.make(rig,ScriptedOperator())
        control.leg_index=1;control.swing_id=8
        with patch.object(rig,'motor_status',side_effect=AssertionError('should not read motor')), \
             self.assertRaisesRegex(Interlock,'目标吸盘'):
            control.gas_action('release',[12],rig.gas_status())
        self.assertEqual(rig.relay.writes,[])

    def test_stop_between_second_attach_and_third_body_does_not_advance(self):
        rig=FourLegRig()
        def stop(control,step):
            if step==10:raise Interlock('stop before front-right body')
        with self.assertRaisesRegex(Interlock,'stop before'):
            self.make(rig,ScriptedOperator(before=stop)).run()
        self.assertNotIn('stage-next fixture-motor 5 5',rig.motion)
        self.assertEqual([ids for command,ids in rig.air if command=='release'],[[4],[8]])
        self.assertEqual(rig.relay.coils,[True]*4+[False]*4)

    def test_long_human_pauses_do_not_expire_any_of_the_four_handoffs(self):
        rig,operator=FourLegRig(),ScriptedOperator(delay=12.)
        self.make(rig,operator).run()
        self.assertEqual(len(operator.steps),18)
        self.assertGreater(rig.t,316.)
        self.assertEqual(rig.m['completed_steps'],4)

    def test_program_and_live_operator_metadata_identify_all_four_cups_and_eighteen_steps(self):
        program=manual_program(4)
        self.assertEqual(len(program),18)
        self.assertEqual([p['cup_id'] for p in program if p['kind']=='release'],list(IDS))
        with tempfile.TemporaryDirectory() as tmp:
            directory=Path(tmp)
            journal=job.Journal(directory,dict(job='f'*32,steps=4,active=True,mode='manual_four_legs',
                                              phase='STARTING',log=str(directory/'events.jsonl')))
            gate=OperatorGate(journal)
            for step in range(18):
                gate.begin(step)
                self.assertEqual(journal.state['manual']['total_steps'],18)
                self.assertEqual(journal.state['manual']['cup_id'],program[step]['cup_id'])

    def test_cache_loader_uses_real_four_leg_boundaries_and_never_generates_implicitly(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);path=root/'four.csv';config=root/'hardware.conf'
            path.write_bytes(b'fixture')
            config.write_text('support_gate_dwell_s=0.3\nsupport_gate_error_deg=0.5\nsupport_gate_speed_deg_s=2\nsupport_gate_timeout_s=10\n')
            expected=[('ready_for_body',-1)]
            for i,leg in enumerate(STAGED_LEG_ORDER):
                expected += [('body_done_before_lift',leg),('complete',-1) if i==3 else ('landed_before_body',leg)]
            meta=dict(boundaries=[dict(kind=k,leg=l,after_index=(i+1)*10) for i,(k,l) in enumerate(expected)],
                      single_leg_swings=4,rows=91,csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),geometry_details={})
            Path(str(path)+'.manifest.json').write_text(json.dumps(meta))
            with patch.object(board.staged_adapter,'prepared',return_value=path) as prepared,patch.object(board.motor,'CONFIG',config):
                plan=board.load_plan(4)
                self.assertEqual(plan.steps,4);self.assertEqual(len(plan.indices),9)
                prepared.assert_called_once_with(4,generate=False,lift70=False)
                with self.assertRaisesRegex(Interlock,'抬腿档位'):
                    board.load_plan(4,lift70=True)
                meta.update(lift_profile='lift70',lift_joint_peaks_deg=[69.5]*4)
                Path(str(path)+'.manifest.json').write_text(json.dumps(meta))
                plan=board.load_plan(4,lift70=True)
                self.assertTrue(plan.lift70)
                self.assertEqual(plan.lift_joint_peaks_deg,(69.5,)*4)
                meta['boundaries'][3]['leg']=1
                Path(str(path)+'.manifest.json').write_text(json.dumps(meta))
                with self.assertRaisesRegex(Interlock,'腿序'):board.load_plan(4,lift70=True)

    def test_lift70_job_rejects_the_default_cache_before_live_preflight(self):
        plan=FourLegRig().plan
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            with patch.object(job,'ROOT',root),patch.object(job,'run_dir',return_value=root), \
                 patch.object(job,'installed_board') as hardware:
                with self.assertRaisesRegex(Interlock,'单足抬腿档位'):
                    job.start(plan_loader=lambda:plan,manual=True,supported_test=True,steps=4,lift70=True)
                hardware.assert_not_called()

    def test_wrong_reference_count_cannot_start_a_four_leg_job(self):
        rig=Rig()
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);directory=root/'run';directory.mkdir(mode=0o700)
            with patch.object(job,'ROOT',root),patch.object(job,'run_dir',return_value=directory), \
                 self.assertRaisesRegex(Interlock,'参考次数'):
                job.start(plan_loader=lambda:rig.plan,manual=True,supported_test=True,steps=4)
        self.assertEqual(rig.motion,[])

    def test_pid_trial_keeps_the_70_degree_plan_and_uses_its_own_journal(self):
        plan = replace(FourLegRig().plan, lift70=True, lift_joint_peaks_deg=(69.5,)*4)
        anchor = dict(motor_session='fixture', motor_run=1)
        motor = dict(log='motor.csv', control_sample=dict(t_s=1.), async_csv=dict(error='none'),
                     r5_pid70_trial_revision=5, r5_pid70_three_leg_35_trial_config_ready=True)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with patch.object(job, 'ROOT', root), patch.object(job, 'run_dir', return_value=root), \
                    patch.object(job, 'load_plan', return_value=plan) as load, \
                    patch.object(job, 'pin_reference', return_value=plan), \
                    patch.object(job, 'installed_board') as hardware, patch.object(job.os, 'fork', return_value=1):
                hardware.return_value.__enter__.return_value.preflight.return_value = (
                    anchor, motor, dict(pressure_log='pressure.csv'))
                state = job.start(manual=True, supported_test=True, steps=4, lift70=True, pid_trial=True)
            load.assert_called_once_with(4, lift70=True)
            self.assertEqual(state['mode'], 'manual_four_legs')
            self.assertEqual(state['trajectory_sha256'], plan.sha)
            self.assertEqual(state['lift_joint_peaks_deg'], plan.lift_joint_peaks_deg)
            self.assertTrue(state['pid_trial'])
            self.assertEqual(state['pid_variant'],PID_DEFAULT_VARIANT)
            self.assertEqual(Path(state['log']).parent, root/'logs/combined_pid70')
            self.assertTrue(Path(state['log']).is_file())

    def test_detached_four_leg_job_consumes_eighteen_real_ipc_permits(self):
        servers=LocalServers(realtime=True)
        self.addCleanup(servers.close)
        servers.rig=FourLegRig();servers.rig.t=time.monotonic();servers.rig.sample()
        base=Path(servers.tmp.name);directory=base/'run';directory.mkdir(mode=0o700)
        servers.rig.private_cache=directory
        cache,config=base/'four.csv',base/'hardware.conf'
        cache.write_bytes(b'four reference');config.write_bytes(b'four config')
        servers.rig.plan=replace(servers.rig.plan,path=str(cache),sha=hashlib.sha256(cache.read_bytes()).hexdigest(),
                                motor_config_sha=hashlib.sha256(config.read_bytes()).hexdigest())
        servers.rig.m['config']=str(config)
        with patch.object(board.motor,'CONFIG',config),patch.object(board.motor,'SOCKET',servers.motor_address), \
             patch.object(board.manual,'SOCKET',servers.gas_address),patch.object(board.Board,'installed',side_effect=servers.ports), \
             patch.object(job,'ROOT',base),patch.object(job,'run_dir',return_value=directory):
            started=job.start(plan_loader=lambda:servers.rig.plan,manual=True,supported_test=True,steps=4)
            accepted=[];deadline=time.monotonic()+45
            try:
                while time.monotonic()<deadline:
                    state=job.status(directory)
                    if not state['active']:break
                    if state.get('manual',{}).get('ready'):
                        reply=request_advance(state,directory)
                        if reply['accepted']:accepted.append(reply['step'])
                    time.sleep(.03)
                state=job.status(directory)
                self.assertEqual(state['phase'],'COMPLETE',state.get('reason'))
                self.assertEqual(state['mode'],'manual_four_legs')
                self.assertEqual(accepted,list(range(18)))
                self.assertEqual(len(state['manual']['history']),18)
                self.assertEqual(servers.rig.m['completed_steps'],4)
                self.assertEqual(len(servers.rig.motion),9)
                self.assertEqual([ids for command,ids in servers.rig.air if command=='release'],[[4],[8],[12],[16]])
                self.assertEqual([ids for command,ids in servers.rig.air if command=='attach'],[[4],[8],[12],[16]])
                self.assertEqual(servers.rig.relay.coils,[True]*4+[False]*4)
                self.assertEqual(servers.errors,[])
            finally:
                if job.status(directory).get('active'):job.stop(directory,expected_job=started['job'])
