# 功能与用途：通过原生执行器和PTY假电机验证联合流程，供板端显式运行集成测试。
"""Optional native PTY integration checks, reusing the accepted R5 fixture."""
import hashlib
import importlib.util
import math
import sys
import unittest
from unittest.mock import patch

from fixture import ROOT, board
from test_unix import LocalServers
from coordination.sequence import OneLeg, Plan
from coordination.manual_control import ManualOneLeg, ManualStaged
from test_manual_sequence import ScriptedOperator


def suite():
    binary = ROOT/'build/R5/r5ctl'
    if not binary.is_file() or not (binary.parent/'r4_pty_motors').is_file():
        raise RuntimeError('原生PTY检查需要板端原有的r5ctl和r4_pty_motors构建产物')
    path = ROOT/'embedded_sim/r5/R5_1/tests/stage_pty_test.py'
    spec = importlib.util.spec_from_file_location('combined_native_fixture',path)
    native = importlib.util.module_from_spec(spec)
    with patch.object(sys,'argv',[str(path),str(binary),str(board.motor.MODEL)]):
        spec.loader.exec_module(native)

    class NativeTrial(native.StagePTY):
        def test_combined_body_trial_ends_with_cancelled_lift_and_four_pumps(self):
            groups = [('startup',-1),('settle',-1),('R5_STAGE_READY',-1),('body_shift',-1),
                      ('body_settle',-1),('R5_STAGE_BEFORE_LIFT',0),('lift',0),('travel',0),
                      ('lower',0),('touchdown',0),('R5_STAGE_LANDING_SETTLE',0),('R5_STAGE_LANDED',0),('done',-1)]
            path = self.root/'body.csv'
            self.write(path,groups)
            meta = board.staged_adapter.csv_details(path,1)
            plan = Plan(str(path),hashlib.sha256(path.read_bytes()).hexdigest(),
                        tuple(b['after_index'] for b in meta['boundaries']),meta['rows'],.03,.5,2.,.5,{})
            gas = LocalServers(realtime=True)
            self.addCleanup(gas.close)
            requests=[]
            def observe(phase,m,g,action):
                if action and action.get('suction_command'):
                    requests.append(action['request_id'])
            factory=lambda:board.Board(gas.rig.settings,gas.rig.policy,str(self.socket))
            with patch.object(board.motor,'CONFIG',self.config),patch.object(board.manual,'SOCKET',gas.gas_address):
                with factory() as io:
                    anchor,_,_=io.preflight()
                    OneLeg(io,plan,anchor,gas.rig.policy.values,observe,lambda:None,body_only=True).run()
                self.assertTrue(board.freeze_owned_motor(anchor,factory)[0])
                self.assertTrue(board.retire_suction(anchor,requests,factory)[0])
                m,g=board.check_body_hold(anchor,factory)
            self.assertEqual(m['state'],'CURRENT_HOLD')
            self.assertEqual(m['stage_gate'],2)
            self.assertTrue(m['stage_cancelled'])
            self.assertEqual(m['completed_steps'],0)
            self.assertEqual(gas.rig.air,[('prepare',[4,8,12,16]),('cancel',[])])
            self.assertEqual(g['coils'],[True]*4+[False]*4)
            self.assertEqual(gas.errors,[])

        def test_combined_one_leg(self):
            groups = [('startup',-1),('settle',-1),('R5_STAGE_READY',-1),('body_shift',-1),
                      ('body_settle',-1),('R5_STAGE_BEFORE_LIFT',0),('lift',0),('travel',0),
                      ('lower',0),('touchdown',0),('R5_STAGE_LANDING_SETTLE',0),('R5_STAGE_LANDED',0),('done',-1)]
            path = self.root/'one.csv'
            self.write(path,groups)
            meta = board.staged_adapter.csv_details(path,1)
            plan = Plan(str(path),hashlib.sha256(path.read_bytes()).hexdigest(),
                        tuple(b['after_index'] for b in meta['boundaries']),meta['rows'],.03,.5,2.,.5,{})
            gas = LocalServers(realtime=True)
            self.addCleanup(gas.close)
            progress = []
            with patch.object(board.motor,'CONFIG',self.config), patch.object(board.manual,'SOCKET',gas.gas_address), \
                 board.Board(gas.rig.settings,gas.rig.policy,str(self.socket)) as io:
                anchor, _, _ = io.preflight()
                OneLeg(io,plan,anchor,gas.rig.policy.values,
                       lambda phase,m,g,action: progress.append(phase),lambda: None).run()
                final = io.motor_status()
                self.assertTrue(io.gas_status()['stage']['body_ready'])
            self.assertEqual(final['state'],'STAGE_COMPLETE')
            self.assertEqual(final['stage_gate'],3)
            self.assertEqual(final['completed_steps'],1)
            self.assertEqual(progress[-1],'COMPLETE')
            self.assertEqual(gas.rig.air,[('prepare',[4,8,12,16]),('release',[4]),('attach',[4])])
            self.assertEqual(gas.errors,[])

        def test_native_manual_left_cycle_has_six_distinct_operator_releases(self):
            groups = [('startup',-1),('settle',-1),('R5_STAGE_READY',-1),('body_shift',-1),
                      ('body_settle',-1),('R5_STAGE_BEFORE_LIFT',0),('lift',0),('travel',0),
                      ('lower',0),('touchdown',0),('R5_STAGE_LANDING_SETTLE',0),('R5_STAGE_LANDED',0),('done',-1)]
            path = self.root/'manual.csv'
            self.write(path,groups)
            meta = board.staged_adapter.csv_details(path,1)
            plan = Plan(str(path),hashlib.sha256(path.read_bytes()).hexdigest(),
                        tuple(b['after_index'] for b in meta['boundaries']),meta['rows'],.03,.5,2.,.5,{})
            gas = LocalServers(realtime=True)
            self.addCleanup(gas.close)
            operator = ScriptedOperator(delay=.08)
            with patch.object(board.motor,'CONFIG',self.config),patch.object(board.manual,'SOCKET',gas.gas_address), \
                 board.Board(gas.rig.settings,gas.rig.policy,str(self.socket)) as ports:
                anchor,_,_ = ports.preflight()
                ManualOneLeg(ports,plan,anchor,gas.rig.policy.values,lambda *_:None,lambda:None,
                             operator=operator).run()
                final = ports.motor_status()
                self.assertTrue(ports.gas_status()['stage']['body_ready'])
            self.assertEqual(operator.steps,list(range(6)))
            self.assertEqual(operator.completed_steps,list(range(6)))
            self.assertEqual(final['state'],'STAGE_COMPLETE')
            self.assertEqual(final['source_phase'],'STAGE_COMPLETE')
            self.assertEqual(final['source_samples_sent'],plan.rows)
            self.assertEqual(final['completed_steps'],1)
            self.assertEqual(gas.rig.air,[('prepare',[4,8,12,16]),('release',[4]),('attach',[4])])
            self.assertEqual(gas.errors,[])

        def test_native_manual_four_leg_round_covers_all_nine_boundaries(self):
            groups=[('startup',-1),('settle',-1),('R5_STAGE_READY',-1)]
            for leg in (0,3,1,2):
                groups += [('body_shift',-1),('body_settle',-1),('R5_STAGE_BEFORE_LIFT',leg)]
                groups += [(phase,leg) for phase in ('lift','travel','lower','touchdown','R5_STAGE_LANDING_SETTLE','R5_STAGE_LANDED')]
            groups += [('done',-1)]
            path=self.root/'manual_four.csv'
            self.write(path,groups)
            meta=board.staged_adapter.csv_details(path,4)
            plan=board.StagedPlan(str(path),hashlib.sha256(path.read_bytes()).hexdigest(),
                                 tuple(b['after_index'] for b in meta['boundaries']),meta['rows'],.03,.5,2.,.5,{},steps=4)
            gas=LocalServers(realtime=True)
            self.addCleanup(gas.close)
            observed_vent=[]
            def before(control,step):
                if step in (4,8,12,16):
                    gas.rig.pressure_override[(4,8,12,16)[(step-4)//4]]=-1.2
                elif step in (5,9,13,17):
                    gas.rig.pressure_override.pop((4,8,12,16)[(step-5)//4],None)
            def observe(phase,m,g,action):
                if phase=='START_SWING':
                    sid=g['stage']['release_id']
                    observed_vent.append((sid,g['pressures'][str(sid)]['pressure_kpa'],g['stage']['swing_ready']))
            operator=ScriptedOperator(delay=.4,before=before)
            with patch.object(board.motor,'CONFIG',self.config),patch.object(board.manual,'SOCKET',gas.gas_address), \
                 board.Board(gas.rig.settings,gas.rig.policy,str(self.socket)) as ports:
                anchor,_,_=ports.preflight()
                ManualStaged(ports,plan,anchor,gas.rig.policy.values,observe,lambda:None,
                             operator=operator).run()
                final=ports.motor_status()
                self.assertTrue(ports.gas_status()['stage']['body_ready'])
            self.assertEqual(operator.steps,list(range(18)))
            self.assertEqual(operator.completed_steps,list(range(18)))
            self.assertEqual(final['state'],'STAGE_COMPLETE')
            self.assertEqual(final['source_phase'],'STAGE_COMPLETE')
            self.assertEqual(final['source_samples_sent'],plan.rows)
            self.assertEqual(final['stage_gate'],9)
            self.assertEqual(final['completed_steps'],4)
            self.assertEqual(observed_vent,[(sid,-1.2,True) for sid in (4,8,12,16)])
            expected=[('prepare',[4,8,12,16])]
            for sid in (4,8,12,16):expected += [('release',[sid]),('attach',[sid])]
            self.assertEqual(gas.rig.air,expected)
            self.assertEqual(gas.rig.relay.coils,[True]*4+[False]*4)
            self.assertEqual(gas.errors,[])

    class RelaxedNativeTrial(native.StagePTY):
        support_error_deg=5.

        def test_native_positive_vent_and_five_degree_gate(self):
            self.assertIn('support_gate_error_deg=5.0\n',self.config.read_text())
            self.assertIn('arrival_tolerance_deg=0.5\n',self.config.read_text())
            groups=[('startup',-1),('settle',-1),('R5_STAGE_READY',-1)]
            for leg in (0,3,1,2):
                groups += [('body_shift',-1),('body_settle',-1),('R5_STAGE_BEFORE_LIFT',leg)]
                groups += [(phase,leg) for phase in ('lift','travel','lower','touchdown','R5_STAGE_LANDING_SETTLE','R5_STAGE_LANDED')]
            groups += [('done',-1)]
            path=self.root/'positive_four.csv';self.write(path,groups)
            meta=board.staged_adapter.csv_details(path,4)
            plan=board.StagedPlan(str(path),hashlib.sha256(path.read_bytes()).hexdigest(),
                                 tuple(b['after_index'] for b in meta['boundaries']),meta['rows'],.03,5.,2.,.5,{},steps=4)
            gas=LocalServers(realtime=True);self.addCleanup(gas.close)
            accepted_errors=[];swings=[]
            def before(control,step):
                if step in (3,7,11,15):
                    gas.rig.pressure_override[(4,8,12,16)[(step-3)//4]]=2.1
                elif step in (5,9,13,17):
                    gas.rig.pressure_override.pop((4,8,12,16)[(step-5)//4],None)
                if step==3:
                    self.channels[0].follow=False
                    self.channels[0].q[3]+=native.fixture.SIGNS[2]*math.radians(3.)
                    state=self.wait(lambda s:2.<s['error_deg']<5. and s['stage_ready'])
                    accepted_errors.append(state['error_deg'])
                elif step==4:
                    self.channels[0].follow=True
            def observe(phase,m,g,action):
                if phase=='START_SWING':
                    sid=g['stage']['release_id']
                    swings.append((sid,g['pressures'][str(sid)]['pressure_kpa']))
            operator=ScriptedOperator(delay=.05,before=before)
            with patch.object(board.motor,'CONFIG',self.config),patch.object(board.manual,'SOCKET',gas.gas_address), \
                 board.Board(gas.rig.settings,gas.rig.policy,str(self.socket)) as ports:
                anchor,_,_=ports.preflight()
                ManualStaged(ports,plan,anchor,gas.rig.policy.values,observe,lambda:None,operator=operator).run()
                final=ports.motor_status()
                self.assertTrue(ports.gas_status()['stage']['body_ready'])
            self.assertEqual(len(accepted_errors),1)
            self.assertEqual([sid for sid,p in swings],[4,8,12,16])
            self.assertTrue(all(p>.5 for sid,p in swings))
            self.assertEqual(operator.completed_steps,list(range(18)))
            self.assertEqual(final['state'],'STAGE_COMPLETE')
            self.assertEqual(final['completed_steps'],4)
            self.assertEqual(final['source_samples_sent'],plan.rows)
            self.assertFalse(final['fault_hold'])
            expected=[('prepare',[4,8,12,16])]
            for sid in (4,8,12,16):expected += [('release',[sid]),('attach',[sid])]
            self.assertEqual(gas.rig.air,expected)
            self.assertEqual(gas.errors,[])

    return unittest.TestSuite([NativeTrial('test_combined_one_leg'),
                               NativeTrial('test_combined_body_trial_ends_with_cancelled_lift_and_four_pumps'),
                               NativeTrial('test_native_manual_left_cycle_has_six_distinct_operator_releases'),
                               NativeTrial('test_native_manual_four_leg_round_covers_all_nine_boundaries'),
                               RelaxedNativeTrial('test_native_positive_vent_and_five_degree_gate')])
