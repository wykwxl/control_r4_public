# 功能与用途：自动化回归：检查联合控制的单足联合状态机、压力证据与互锁，用于板端或隔离测试环境中的功能验证。
import unittest
from unittest.mock import patch

from fixture import Rig
from coordination.sequence import Interlock, feedback, initial


class CombinedSequence(unittest.TestCase):
    def setUp(self):
        self.rig = Rig()

    def test_one_leg_order_gates_outputs_and_final_hold(self):
        r = self.rig
        permits = []
        def observe(phase, m, g, action):
            r.observe(phase,m,g,action)
            if action:
                permits.append((phase, m['stage_gate'], m['stage_ready'], g['stage']['body_ready'],
                                g['stage']['swing_ready'], m['state'], m['gate_stable_s']))
        r.controller(observe=observe).run()
        self.assertEqual(r.motion,['stage-start 1 '+r.plan.path,'stage-next fixture-motor 5 1','stage-next fixture-motor 5 2'])
        self.assertEqual(r.air,[('prepare',[4,8,12,16]),('release',[4]),('attach',[4])])
        by_phase = {item[0]:item for item in permits}
        self.assertEqual(by_phase['START_BODY'][1:5],(1,True,True,False))
        self.assertEqual(by_phase['START_SWING'][1:5],(2,True,False,True))
        self.assertEqual(by_phase['SEND_RELEASE'][5], 'STAGE_WAIT')
        self.assertGreaterEqual(by_phase['SEND_RELEASE'][6],r.plan.dwell)
        self.assertEqual(by_phase['SEND_ATTACH'][5],'STAGE_COMPLETE')
        self.assertEqual(r.phases[-1],'COMPLETE')
        self.assertEqual(r.relay.coils,[True]*4+[False]*4)

    def test_idle_outputs_and_healthy_feedback_are_required(self):
        r=self.rig
        for change in ('relay','active','axis','fault','home'):
            m,g=r.motor_status(),r.gas_status()
            if change=='relay':g['coils'][3]=True
            if change=='active':g['stage']['active']=True
            if change=='axis':m['feedback_fresh_axes'][5]=0
            if change=='fault':m['fault_hold']=True
            if change=='home':m['home_verified']=False
            with self.subTest(change=change),self.assertRaises(Interlock):
                initial(m,g,r.clock(),r.policy.values)
        self.assertEqual(r.motion+r.air,[])

    def test_initial_load_pressure_of_either_sign_is_not_a_start_gate(self):
        r=self.rig
        m,g=r.motor_status(),r.gas_status()
        for sid,value in zip(('4','8','12','16'),(.6,-.6,2.,-6.)):
            g['pressures'][sid]['pressure_kpa']=value
        anchor=initial(m,g,r.clock(),r.policy.values)
        self.assertEqual(anchor['motor_run'],m['stage_run']+1)
        self.assertEqual(r.motion+r.air,[])

    def test_invalid_pressure_still_blocks_start_after_zero_gate_removed(self):
        r=self.rig
        for change in ('nan','infinite','out_of_range','invalid','stale'):
            m,g=r.motor_status(),r.gas_status()
            p=g['pressures']['16']
            if change=='nan':p['pressure_kpa']=float('nan')
            if change=='infinite':p['pressure_kpa']=float('inf')
            if change=='out_of_range':p['pressure_kpa']=102.
            if change=='invalid':p['valid']=False
            if change=='stale':p['sample_at']-=1.3
            with self.subTest(change=change),self.assertRaises(Interlock):
                initial(m,g,r.clock(),r.policy.values)
        self.assertEqual(r.motion+r.air,[])

    def test_removed_start_gate_does_not_bypass_four_cup_attach_threshold(self):
        r=self.rig
        r.pressure_override[16]=.6
        r.sample()
        with self.assertRaises(Interlock):
            r.controller().run()
        self.assertEqual(len(r.motion),1)
        self.assertEqual(r.air,[('prepare',[4,8,12,16])])
        self.assertNotIn('START_BODY',r.phases)

    def test_removed_start_gate_does_not_bypass_residual_vacuum_gate(self):
        r=self.rig
        def residual_vacuum():
            if r.stage.release_id==4:r.pressure_override[4]=-.6
        r.injection=residual_vacuum
        with self.assertRaisesRegex(Interlock,'ID4排气确认超时'):
            r.controller().run()
        self.assertEqual(len(r.motion),2)
        self.assertEqual(r.air,[('prepare',[4,8,12,16]),('release',[4])])
        self.assertNotIn('START_SWING',r.phases)

    def test_confirmed_support_pressure_changes_during_body_do_not_abort_the_sequence(self):
        for pressure in (-19.9, -5., .6):
            with self.subTest(pressure=pressure):
                r=Rig()
                def pressure_change():
                    if r.m['state']=='CSV' and r.m['stage_gate']==1:r.pressure_override[8]=pressure
                r.injection=pressure_change
                r.controller().run()
                self.assertEqual(r.air,[('prepare',[4,8,12,16]),('release',[4]),('attach',[4])])
                self.assertEqual(len(r.motion),3)
                self.assertEqual(r.phases[-1],'COMPLETE')

    def test_confirmed_support_pressure_changes_during_swing_do_not_prevent_reattach(self):
        r=self.rig
        def lose_support():
            if r.m['state']=='CSV' and r.m['stage_gate']==2:r.pressure_override[12]=-4.
        r.injection=lose_support
        r.controller().run()
        self.assertEqual(r.air[-1],('attach',[4]))
        self.assertEqual(r.relay.coils,[True]*4+[False]*4)
        self.assertEqual(r.phases[-1],'COMPLETE')

    def test_invalid_feedback_during_motion_still_aborts(self):
        for gate in (1,2):
            with self.subTest(gate=gate):
                r=Rig()
                getter=r.gas_status
                def invalid():
                    gas=getter()
                    if r.m['state']=='CSV' and r.m['stage_gate']==gate:
                        gas['pressures']['8']['valid']=False
                    return gas
                with patch.object(r,'gas_status',side_effect=invalid),self.assertRaisesRegex(Interlock,'ID8'):
                    r.controller().run()
                self.assertNotIn(('attach',[4]),r.air)

    def test_recovered_permission_with_new_revision_still_aborts_current_motion(self):
        r=self.rig
        getter=r.gas_status
        def changed():
            reply=getter()
            if r.m['state']=='CSV' and r.m['stage_gate']==1:
                reply['stage']['state_revision']+=2
            return reply
        with patch.object(r,'gas_status',side_effect=changed), self.assertRaisesRegex(Interlock,'许可曾变化'):
            r.controller().run()
        self.assertEqual(r.air,[('prepare',[4,8,12,16])])

    def test_motor_interruption_on_last_read_before_vent_prevents_valve_request(self):
        r=self.rig
        def observe(phase, m, g, action):
            r.observe(phase,m,g,action)
            if phase=='BODY_SHIFT' and m['stage_gate']==2 and m['gate_stable_s']>=r.plan.dwell:
                r.motor_action('hold')
        with self.assertRaises(Interlock):
            r.controller(observe=observe).run()
        self.assertNotIn(('release',[4]),r.air)

    def test_manual_takeover_or_restarted_services_retire_old_permits(self):
        for change in ('motor_session','gas_session','motor_hold','other_gas_request'):
            r=Rig()
            def takeover():
                if r.m['stage_gate'] != 1 or not r.stage.active:return
                if change=='motor_session':r.m['stage_session']='replacement'
                if change=='gas_session':r.stage.session='replacement'
                if change=='motor_hold':r.motor_action('hold')
                if change=='other_gas_request':r.stage.invalidate('fixture manual takeover')
            r.injection=takeover
            with self.subTest(change=change),self.assertRaises(Interlock):
                r.controller().run()
            self.assertFalse(any(command.startswith('stage-next') for command in r.motion))

    def test_wrong_foot_gate_and_premature_final_index_are_rejected(self):
        for key,gate,bad in [('stage_next_leg',2,3),('index',3,39),('completed_steps',3,0)]:
            r=Rig()
            getter=r.motor_status
            def corrupt():
                m=getter()
                if m['stage_gate']==gate:m[key]=bad
                return m
            with patch.object(r,'motor_status',side_effect=corrupt):
                with self.subTest(key=key),self.assertRaises(Interlock):
                    r.controller().run()
            self.assertNotIn(('attach',[4]),r.air)
            if gate==2:self.assertNotIn(('release',[4]),r.air)

    def test_time_alone_never_authorizes_lift(self):
        r=self.rig
        def trapped():
            if r.stage.release_id==4:r.pressure_override[4]=-9.
        r.injection=trapped
        with self.assertRaisesRegex(Interlock,'超时'):
            r.controller().run()
        self.assertEqual(len(r.motion),2)
        self.assertEqual(r.relay.coils[4],True)

    def test_completed_reference_with_joints_still_moving_waits_before_resealing(self):
        r=self.rig
        def moving():
            if r.m['state']=='STAGE_COMPLETE':
                r.m['q_deg'][0] = -.2 if r.m['q_deg'][0]>0 else .2
                r.m['error_deg'] = .2
        r.injection=moving
        with self.assertRaisesRegex(Interlock,'SWING_FL等待超时'):
            r.controller().run()
        self.assertNotIn(('attach',[4]),r.air)

    def test_stale_pressure_or_readback_with_real_source_timestamps(self):
        r=self.rig
        for stale in ('sensor','relay','status'):
            g=r.gas_status()
            if stale=='sensor':g['pressures']['8']['sample_at']-=1.3
            if stale=='relay':g['relay_age_s']=1.3
            if stale=='status':g['stage']['monotonic_s']-=1.3
            with self.subTest(stale=stale),self.assertRaises(Interlock):
                feedback(g,r.clock(),r.policy.values)

    def test_ambiguous_relay_ack_is_never_replayed(self):
        r=self.rig
        send=r.gas_action
        def lost(command,*args):
            reply=send(command,*args)
            if command=='release':raise TimeoutError('reply lost after vent applied')
            return reply
        with patch.object(r,'gas_action',side_effect=lost),self.assertRaises(TimeoutError):
            r.controller().run()
        self.assertEqual(r.air.count(('release',[4])),1)
        self.assertEqual(len(r.motion),2)

    def test_stop_after_logging_intent_before_motor_dispatch(self):
        r=self.rig
        def stop():
            if r.phases and r.phases[-1]=='START_BODY':raise Interlock('fixture stop')
        with self.assertRaisesRegex(Interlock,'fixture stop'):
            r.controller(checkpoint=stop).run()
        self.assertEqual(len(r.motion),1)

    def test_invalid_pressure_between_ready_observation_and_motor_dispatch_is_rejected(self):
        r=self.rig
        def observe(phase, m, g, action):
            if phase=='START_SWING':
                r.t+=.01
                r.sample()
                r.readings['8']['valid']=False
        with self.assertRaises(Interlock):
            r.controller(observe=observe).run()
        self.assertEqual(len(r.motion),2)

    def test_site_limit_must_be_measured_positive_and_cover_both_metrics(self):
        for limit in (None,0,-1,float('nan'),float('inf'),1.1):
            with self.subTest(limit=limit),self.assertRaises(Interlock):self.rig.plan.check_allowance(limit)
        self.rig.plan.check_allowance(2.)

    def test_rejected_unsafe_step_count_in_normal_entry(self):
        from coordination.cli import main
        import contextlib,io
        for count in ('0','2','4'):
            with self.subTest(count=count),contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                main(['start','--steps',count])
