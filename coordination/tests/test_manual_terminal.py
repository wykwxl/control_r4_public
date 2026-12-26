# 功能与用途：自动化回归：检查联合控制的轨迹末行进入持续保持的后台协议，用于板端或隔离测试环境中的功能验证。
"""Native final-row to persistent-hold protocol regressions; no real devices."""
import unittest
from unittest.mock import patch

from fixture import Rig
from test_manual_four_legs import FourLegRig
from test_manual_sequence import ScriptedOperator
from coordination.manual_control import ManualOneLeg, ManualStaged
from coordination.sequence import IDS, STAGED_LEG_ORDER, Interlock


class ManualTerminal(unittest.TestCase):
    def make(self, rig, steps, operator):
        controller=ManualOneLeg if steps==1 else ManualStaged
        return controller(rig,rig.plan,rig.anchor(),rig.policy.values,rig.observe,lambda:None,
                          operator=operator,clock=rig.clock,sleep=rig.sleep)

    def terminal_status(self, rig, **changes):
        original=rig.motor_status
        def status():
            motor=original()
            if motor['state']=='STAGE_COMPLETE':
                motor.update(changes)
            return motor
        return status

    def test_entry_and_persistent_terminal_phases_finish_both_manual_cycles(self):
        for rig_type,steps in ((Rig,1),(FourLegRig,4)):
            for phase in ('done','STAGE_COMPLETE'):
                with self.subTest(steps=steps,phase=phase):
                    rig,operator=rig_type(),ScriptedOperator(delay=.3)
                    with patch.object(rig,'motor_status',side_effect=self.terminal_status(rig,source_phase=phase)):
                        self.make(rig,steps,operator).run()
                    self.assertEqual(operator.steps,list(range(2+4*steps)))
                    self.assertEqual(operator.completed_steps,operator.steps)
                    expected=[('prepare',list(IDS))]
                    for sid in IDS[:steps]:
                        expected += [('release',[sid]),('attach',[sid])]
                    self.assertEqual(rig.air,expected)
                    self.assertEqual(rig.phases[-1],'COMPLETE')
                    self.assertEqual(rig.relay.coils,[True]*4+[False]*4)

    def test_other_source_phases_cannot_authorize_final_reattach(self):
        for rig_type,steps in ((Rig,1),(FourLegRig,4)):
            for phase in ('WAIT','CURRENT_HOLD','FAULT_HOLD','body_shift','R5_STAGE_LANDED',''):
                with self.subTest(steps=steps,phase=phase):
                    rig=rig_type()
                    with patch.object(rig,'motor_status',side_effect=self.terminal_status(rig,source_phase=phase)), \
                         self.assertRaises(Interlock):
                        self.make(rig,steps,ScriptedOperator()).run()
                    self.assertEqual(rig.air[-1],('release',[IDS[steps-1]]))

    def test_persistent_phase_still_requires_complete_final_gate_evidence(self):
        for rig_type,steps in ((Rig,1),(FourLegRig,4)):
            mutations=dict(stage_gate=2*steps,stage_kind='landed_before_body',
                           stage_leg=STAGED_LEG_ORDER[steps-1],completed_steps=steps-1,
                           motion_completed=False,source_samples_sent=0,index=0,
                           stage_active=True,stage_waiting=True)
            for field,value in mutations.items():
                with self.subTest(steps=steps,field=field):
                    rig=rig_type()
                    status=self.terminal_status(rig,source_phase='STAGE_COMPLETE',**{field:value})
                    with patch.object(rig,'motor_status',side_effect=status),self.assertRaises(Interlock):
                        self.make(rig,steps,ScriptedOperator()).run()
                    self.assertEqual(rig.air[-1],('release',[IDS[steps-1]]))
