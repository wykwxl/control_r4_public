# 功能与用途：自动化回归：检查联合控制的软吸盘排气压力容差及原电机停稳门，用于板端或隔离测试环境中的功能验证。
"""Positive vent pressure and shared motor tolerance through the real gas engine."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from fixture import Rig, board
from test_manual_four_legs import FourLegRig
from test_manual_sequence import ScriptedOperator
from coordination.manual_control import ManualOneLeg, ManualStaged
from coordination.sequence import IDS, STAGED_LEG_ORDER, Interlock


def loaded_vent(rig):
    original=rig.sample
    def sample():
        original()
        for i,sid in enumerate(IDS):
            if rig.relay.coils[i+4] and sid not in rig.pressure_override:
                rig.readings[str(sid)]['pressure_kpa']=2.1
    rig.sample=sample


class ReleaseRelaxation(unittest.TestCase):
    def manual(self, rig, steps, operator):
        cls=ManualOneLeg if steps==1 else ManualStaged
        return cls(rig,rig.plan,rig.anchor(),rig.policy.values,rig.observe,lambda:None,
                   operator=operator,clock=rig.clock,sleep=rig.sleep)

    def test_automatic_left_cycle_accepts_positive_pressure_at_release_dispatch_and_swing(self):
        rig=Rig();loaded_vent(rig)
        rig.controller().run()
        self.assertEqual(rig.air,[('prepare',list(IDS)),('release',[4]),('attach',[4])])
        self.assertEqual(rig.phases[-1],'COMPLETE')
        self.assertEqual(rig.relay.coils,[True]*4+[False]*4)

    def test_manual_one_and_four_cycles_accept_positive_vent_and_error_above_two_degrees(self):
        for rig_type,steps in ((Rig,1),(FourLegRig,4)):
            with self.subTest(steps=steps):
                rig=rig_type();loaded_vent(rig);rig.plan=replace(rig.plan,error_deg=5.)
                original=rig.motor_status
                def measured():
                    m=original()
                    if m['stage_gate']>=2 and m['state'] in ('STAGE_WAIT','STAGE_COMPLETE'):
                        m['q_deg'][2]=m['target_deg'][2]+3.
                        m['error_deg']=3.
                    return m
                operator=ScriptedOperator(delay=.3)
                with patch.object(rig,'motor_status',side_effect=measured):
                    self.manual(rig,steps,operator).run()
                self.assertEqual(operator.completed_steps,list(range(2+4*steps)))
                expected=[('prepare',list(IDS))]
                for sid in IDS[:steps]:expected += [('release',[sid]),('attach',[sid])]
                self.assertEqual(rig.air,expected)
                self.assertEqual(rig.phases[-1],'COMPLETE')

    def test_confirmed_vent_pressure_changes_during_swing_allow_reattach(self):
        for pressure in (-.6,-1.2,-1.5,-2.):
            with self.subTest(pressure=pressure):
                rig=Rig();loaded_vent(rig);observed=[]
                def residual():
                    if rig.relay.coils[4] and rig.stage.cups[4].ready:
                        rig.pressure_override[4]=pressure
                    elif not rig.relay.coils[4]:
                        rig.pressure_override.pop(4,None)
                def observe(phase,m,g,action):
                    rig.observe(phase,m,g,action)
                    if phase=='SWING_FL' and g['pressures']['4']['pressure_kpa']==pressure:
                        observed.append(g['stage']['swing_ready'])
                rig.injection=residual
                rig.controller(observe=observe).run()
                self.assertTrue(observed)
                self.assertTrue(all(observed))
                self.assertEqual(rig.air,[('prepare',list(IDS)),('release',[4]),('attach',[4])])
                self.assertEqual(rig.phases[-1],'COMPLETE')

    def test_manual_wait_and_all_four_swings_keep_confirmed_release_permission(self):
        rig=FourLegRig();seen=[]
        def before(control,step):
            if step in (4,8,12,16):
                sid=IDS[(step-4)//4]
                self.assertTrue(rig.stage.cups[sid].ready)
                rig.pressure_override[sid]=-1.2
            elif step in (5,9,13,17):
                rig.pressure_override.pop(IDS[(step-5)//4],None)
        def observe(phase,m,g,action):
            rig.observe(phase,m,g,action)
            if phase=='START_SWING':
                sid=g['stage']['release_id']
                seen.append((sid,g['pressures'][str(sid)]['pressure_kpa'],g['stage']['swing_ready']))
        operator=ScriptedOperator(delay=.45,before=before)
        control=self.manual(rig,4,operator);control.observe=observe
        control.run()
        self.assertEqual(seen,[(sid,-1.2,True) for sid in IDS])
        self.assertEqual(operator.completed_steps,list(range(18)))
        self.assertEqual(rig.phases[-1],'COMPLETE')
        self.assertEqual(rig.relay.coils,[True]*4+[False]*4)

    def test_disabled_vent_numeric_guard_still_rejects_invalid_vent_feedback(self):
        for field,value in (('valid',False),('fresh',False),('pressure_kpa',float('nan')),
                            ('pressure_kpa',102.)):
            with self.subTest(field=field,value=value):
                rig=Rig();getter=rig.gas_status
                def invalid():
                    gas=getter()
                    if rig.m['state']=='CSV' and rig.m['stage_gate']==2:
                        gas['pressures']['4'][field]=value
                    return gas
                with patch.object(rig,'gas_status',side_effect=invalid),self.assertRaises(Interlock):
                    rig.controller().run()
                self.assertNotIn(('attach',[4]),rig.air)

    def test_motor_settling_can_continue_after_gas_ready_without_a_false_gas_timeout(self):
        rig=Rig();loaded_vent(rig);rig.plan=replace(rig.plan,error_deg=5.)
        original=rig.motor_status;vent_started=[]
        def settling():
            m=original()
            if rig.relay.coils[4] and m['state']=='STAGE_WAIT' and m['stage_gate']==2:
                if not vent_started:vent_started.append(rig.clock())
                if rig.clock()-vent_started[0]<4.:
                    m.update(stage_ready=False,gate_reason='speed_error',gate_stable_s=0.)
            return m
        with patch.object(rig,'motor_status',side_effect=settling):
            self.manual(rig,1,ScriptedOperator()).run()
        self.assertIsNone(rig.stage.fault)
        self.assertGreater(rig.t-vent_started[0],4.)
        self.assertEqual(rig.phases[-1],'COMPLETE')

    def test_board_plan_uses_the_same_five_degree_config_as_the_native_controller(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);csv=root/'four.csv';config=root/'hardware.conf'
            csv.write_bytes(b'fixture')
            payload=('arrival_tolerance_deg=0.5\nsupport_gate_dwell_s=0.3\nsupport_gate_error_deg=5\n'
                     'support_gate_speed_deg_s=2\nsupport_gate_timeout_s=10\n')
            config.write_text(payload)
            gates=[('ready_for_body',-1)]
            for i,leg in enumerate(STAGED_LEG_ORDER):
                gates += [('body_done_before_lift',leg),('complete',-1) if i==3 else ('landed_before_body',leg)]
            meta=dict(boundaries=[dict(kind=k,leg=l,after_index=(i+1)*10) for i,(k,l) in enumerate(gates)],
                      single_leg_swings=4,rows=91,csv_sha256=hashlib.sha256(csv.read_bytes()).hexdigest(),geometry_details={})
            Path(str(csv)+'.manifest.json').write_text(json.dumps(meta))
            with patch.object(board.staged_adapter,'prepared',return_value=csv),patch.object(board.motor,'CONFIG',config):
                plan=board.load_plan(4)
            self.assertEqual(plan.error_deg,5.)
            self.assertEqual(plan.motor_config_sha,hashlib.sha256(config.read_bytes()).hexdigest())
            self.assertEqual(config.read_text(),payload)
