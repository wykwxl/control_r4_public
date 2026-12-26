# 功能与用途：自动化回归：检查联合控制的单足人工逐段推进与吸盘配合，用于板端或隔离测试环境中的功能验证。
"""Board-only manual pacing contracts with actual suction logic, no devices."""
import unittest
from unittest.mock import patch

from fixture import Rig
from coordination.manual_control import ManualOneLeg
from coordination.sequence import Interlock


class ScriptedOperator:
    """Test operator, explicitly releases each separate step after a delay."""
    def __init__(self, delay=0., before=None):
        self.delay, self.before = delay, before
        self.steps, self.completed_steps, self.boundaries = [], [], []

    def wait(self, control, step, check):
        if self.before:
            self.before(control, step)
        start = control.clock()
        while True:
            motor, gas = control.inspect('MANUAL_WAIT')
            ready = check(motor, gas)
            if ready and control.clock()-start >= self.delay:
                self.steps.append(step)
                self.boundaries.append((step,motor['state'],motor['stage_gate'],motor['index'],tuple(gas['coils'])))
                return motor, gas
            if control.clock()-start > self.delay+30:
                raise AssertionError('test operator never became ready')
            control.sleep(.075)

    def completed(self, control, motor, gas):
        self.completed_steps.append(self.steps[-1])

    def finished(self, control, motor, gas):
        control.observe('COMPLETE',motor,gas,dict(completed_steps=control.requested_steps,manual_steps=len(self.steps)))


class ManualSequence(unittest.TestCase):
    def make(self, rig, operator, **kwargs):
        return ManualOneLeg(rig,rig.plan,rig.anchor(),rig.policy.values,rig.observe,lambda:None,
                            operator=operator,clock=rig.clock,sleep=rig.sleep,**kwargs)

    def test_six_explicit_steps_preserve_first_body_and_one_complete_left_cycle(self):
        rig, operator = Rig(), ScriptedOperator()
        self.make(rig,operator).run()
        self.assertEqual(operator.steps,list(range(6)))
        self.assertEqual(operator.completed_steps,list(range(6)))
        self.assertEqual(rig.motion,['stage-start 1 '+rig.plan.path,'stage-next fixture-motor 5 1','stage-next fixture-motor 5 2'])
        self.assertEqual(rig.air,[('prepare',[4,8,12,16]),('release',[4]),('attach',[4])])
        self.assertEqual([item[2] for item in operator.boundaries],[0,1,1,2,2,3])
        self.assertEqual(rig.m['completed_steps'],1)
        self.assertEqual(rig.phases[-1],'COMPLETE')
        self.assertEqual(rig.relay.coils,[True]*4+[False]*4)

    def test_human_pauses_exceed_action_deadlines_without_restarting_or_retiming_actions(self):
        rig, operator = Rig(), ScriptedOperator(delay=12.)
        self.make(rig,operator).run()
        self.assertEqual(len(operator.steps),6)
        self.assertGreater(rig.t,172.)
        self.assertIsNone(rig.stage.fault)
        self.assertEqual(len(rig.motion),3)

    def test_each_pause_keeps_the_expected_motor_and_pump_valve_outputs(self):
        rig, operator = Rig(), ScriptedOperator(delay=.9)
        self.make(rig,operator).run()
        coils=[row[4] for row in operator.boundaries]
        self.assertEqual(coils[0],(False,)*8)
        self.assertEqual(coils[1],(False,)*8)
        self.assertEqual(coils[2],(True,)*4+(False,)*4)
        self.assertEqual(coils[3],(True,)*4+(False,)*4)
        self.assertEqual(coils[4],(False,True,True,True,True,False,False,False))
        self.assertEqual(coils[5],coils[4])

    def test_stopped_at_operator_pause_cannot_dispatch_the_next_action(self):
        rig=Rig()
        def stop(control,step):
            if step==3:raise Interlock('operator test stop')
        with self.assertRaisesRegex(Interlock,'test stop'):
            self.make(rig,ScriptedOperator(before=stop)).run()
        self.assertEqual(len(rig.motion),2)
        self.assertEqual(rig.air,[('prepare',[4,8,12,16])])

    def test_landed_cup_can_wait_for_reattach_without_being_treated_as_a_support(self):
        rig=Rig()
        def landed_pressure(control,step):
            if step==5:
                rig.pressure_override[4]=.6
                rig.sleep(.3)
        original=rig.gas_action
        def send(command,*args):
            result=original(command,*args)
            if command=='attach':rig.pressure_override.pop(4,None)
            return result
        with patch.object(rig,'gas_action',side_effect=send):
            self.make(rig,ScriptedOperator(delay=.3,before=landed_pressure)).run()
        self.assertEqual(rig.air[-1],('attach',[4]))
        self.assertEqual(rig.phases[-1],'COMPLETE')

    def test_invalid_feedback_while_human_waits_still_aborts(self):
        rig=Rig()
        original=rig.gas_status
        def invalid():
            result=original()
            if rig.m['stage_gate']==2:result['pressures']['8']['valid']=False
            return result
        with patch.object(rig,'gas_status',side_effect=invalid),self.assertRaisesRegex(Interlock,'ID8'):
            self.make(rig,ScriptedOperator(delay=.3)).run()
        self.assertNotIn(('release',[4]),rig.air)

    def test_first_build_and_release_conditions_are_not_bypassed_by_operator(self):
        for trapped in ('build','vent'):
            rig=Rig()
            def inject():
                if trapped=='build' and rig.relay.coils[3]:rig.pressure_override[16]=0.
                if trapped=='vent' and rig.stage.release_id==4:rig.pressure_override[4]=-9.
            rig.injection=inject
            with self.subTest(trapped=trapped),self.assertRaises(Interlock):
                self.make(rig,ScriptedOperator()).run()
            self.assertNotIn('START_SWING',rig.phases)

    def test_native_ready_is_still_needed_before_swing_dispatch(self):
        rig=Rig()
        original=rig.motor_status
        def not_ready():
            motor=original()
            if motor['stage_gate']==2:
                motor['stage_ready']=False
                motor['gate_reason']='position_error'
                motor['gate_stable_s']=0.
                motor['error_deg']=.84
            return motor
        with patch.object(rig,'motor_status',side_effect=not_ready),self.assertRaisesRegex(Interlock,'BODY_SHIFT等待超时'):
            self.make(rig,ScriptedOperator()).run()
        self.assertNotIn(('release',[4]),rig.air)

    def test_confirmed_support_pressure_excursion_is_recorded_without_restoring_old_guard(self):
        rig=Rig()
        def inject():
            if rig.m['state']=='CSV' and rig.m['stage_gate']==1:rig.pressure_override[16]=-19.9
        rig.injection=inject
        self.make(rig,ScriptedOperator(delay=.3)).run()
        self.assertEqual(rig.phases[-1],'COMPLETE')
        self.assertEqual(rig.gas_status()['pressures']['16']['pressure_kpa'],-19.9)
