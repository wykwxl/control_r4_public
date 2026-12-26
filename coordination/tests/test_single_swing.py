# 功能与用途：在板端用虚拟电机和真实吸盘状态机验证独立P003随腿推进的14段、归属及放行。
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from fixture import Rig, board
from test_manual_sequence import ScriptedOperator
from coordination import job
from coordination.manual_control import ManualStaged, manual_program
from coordination.sequence import IDS, STAGED_LEG_ORDER, Interlock


class SingleSwingRig(Rig):
    def __init__(self):
        super().__init__()
        old = self.plan
        self.plan = board.SingleSwingPlan(old.path, old.sha, (10, 20, 30, 40, 50), 51,
                                          old.dwell, old.error_deg, old.speed_deg_s, old.settle_timeout,
                                          old.geometry, steps=4, lift70=True, lift_joint_peaks_deg=(69.5,)*4)
        self.m.update(r5_single_swing_revision=1, r5_single_swing_config_ready=True)

    def motor_action(self, command):
        motor = self.m
        if command == 'stage-start-single-swing '+self.plan.path and motor['state'] == 'WAIT':
            motor.update(state='BRIDGE', stage_active=True, stage_mode=True, stage_profile='r5_single_swing',
                         single_swing_parameter_profile='P003', stage_pid70_trial='baseline',
                         stage_run=motor['stage_run']+1, version='R5_1', trajectory_path=self.plan.path,
                         requested_steps=4, samples=self.plan.rows)
        elif command == (f"stage-next-single-swing {motor['stage_session']} "
                         f"{motor['stage_run']} {motor['stage_gate']}") and motor['stage_ready']:
            motor.update(state='CSV', stage_ready=False, stage_waiting=False)
        else:
            raise AssertionError('unexpected command '+command)
        self.motion.append(command)
        self.entered = self.t
        return 'OK fixture'

    def motor_status(self):
        motor = self.m
        if motor['stage_active'] and not motor['stage_waiting'] and self.t-self.entered >= .65:
            count = motor['stage_gate']
            complete = count == 4
            phase = 'done' if complete else 'R5_STAGE_READY' if count == 0 else 'R5_STAGE_LANDED'
            kind = 'complete' if complete else 'ready_for_swing' if count == 0 else 'landed_before_swing'
            index = self.plan.indices[count]
            motor.update(state='STAGE_WAIT', stage_gate=count+1, stage_kind=kind, source_phase=phase,
                         index=index, stage_leg=STAGED_LEG_ORDER[count-1] if 0 < count < 4 else -1,
                         stage_next_leg=-1 if complete else STAGED_LEG_ORDER[count], completed_steps=count,
                         stage_active=not complete, stage_waiting=not complete, source_samples_sent=index+1)
            self.entered = self.t
        if motor['stage_waiting']:
            elapsed = self.t-self.entered
            motor.update(gate_reason='stable_dwell', gate_stable_s=elapsed, stage_ready=elapsed >= .5)
        if motor['stage_kind'] == 'complete' and self.t-self.entered >= .5:
            motor.update(state='STAGE_COMPLETE', motion_completed=True)
        return copy.deepcopy(motor)


class SingleSwingControl(unittest.TestCase):
    def controller(self, rig, operator, **options):
        anchor = dict(rig.anchor(), coordination_profile='r5_single_swing')
        return ManualStaged(rig, rig.plan, anchor, rig.policy.values, rig.observe, lambda: None,
                            operator=operator, clock=rig.clock, sleep=rig.sleep, **options)

    def test_four_legs_have_fourteen_releases_five_motor_commands_and_nine_gas_actions(self):
        rig, operator = SingleSwingRig(), ScriptedOperator()
        self.controller(rig, operator).run()
        self.assertEqual(operator.completed_steps, list(range(14)))
        self.assertEqual(rig.motion, ['stage-start-single-swing '+rig.plan.path]+
                         [f'stage-next-single-swing fixture-motor 5 {gate}' for gate in range(1, 5)])
        expected = [('prepare', list(IDS))]
        for sid in IDS:
            expected.extend((('release', [sid]), ('attach', [sid])))
        self.assertEqual(rig.air, expected)
        self.assertEqual(rig.m['completed_steps'], 4)
        self.assertEqual(rig.m['source_samples_sent'], 51)
        self.assertEqual(rig.relay.coils, [True]*4+[False]*4)
        self.assertEqual(rig.phases[-1], 'COMPLETE')
        program = manual_program(4, swing_advance=True)
        self.assertEqual(len(program), 14)
        self.assertNotIn('body', [step['kind'] for step in program])
        self.assertEqual([step['cup_id'] for step in program if step['kind'] == 'release'], list(IDS))

    def test_foreign_motor_profile_or_parameter_identity_stops_before_first_vent(self):
        for field, value in (('stage_profile', 'r5_free'), ('single_swing_parameter_profile', 'P002'),
                             ('stage_pid70_trial', 'three_leg_bias35')):
            rig = SingleSwingRig()

            def swap(_control, step):
                if step == 2:
                    rig.m[field] = value

            with self.subTest(field=field), self.assertRaisesRegex(Interlock, '身份'):
                self.controller(rig, ScriptedOperator(before=swap)).run()
            self.assertEqual(rig.air, [('prepare', list(IDS))])

    def test_revoked_permission_on_last_motor_read_prevents_venting(self):
        class RevokedRig(SingleSwingRig):
            revoke = False
            reads = 0

            def motor_status(self):
                state = super().motor_status()
                if self.revoke:
                    self.reads += 1
                    if self.reads >= 2:
                        state['stage_ready'] = False
                return state

        rig = RevokedRig()

        def revoke(_control, step):
            if step == 2:
                rig.revoke = True

        with self.assertRaisesRegex(Interlock, '停稳许可已撤销'):
            self.controller(rig, ScriptedOperator(before=revoke)).run()
        self.assertEqual(rig.air, [('prepare', list(IDS))])

    def test_final_waiting_gate_cannot_be_used_as_completed_landing(self):
        rig = SingleSwingRig()
        control = self.controller(rig, ScriptedOperator())
        control.run()
        state = rig.motor_status()
        control.gate(state, 5)
        waiting = dict(state, state='STAGE_WAIT', motion_completed=False)
        control.gate(waiting, 5, settling=True)
        with self.assertRaisesRegex(Interlock, '等待点'):
            control.gate(waiting, 5)

    def test_start_records_new_mode_log_directory_and_owned_profile(self):
        plan = SingleSwingRig().plan
        anchor = dict(motor_session='fixture', motor_run=1)
        motor = dict(log='motor.csv', r5_single_swing_revision=1, r5_single_swing_config_ready=True)
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            with patch.object(job, 'ROOT', root), patch.object(job, 'run_dir', return_value=root), \
                    patch.object(job, 'load_single_swing_plan', return_value=plan), \
                    patch.object(job, 'pin_reference', return_value=plan), \
                    patch.object(job, 'installed_board') as ports, patch.object(job.os, 'fork', return_value=1):
                ports.return_value.__enter__.return_value.preflight.return_value = (
                    anchor, motor, dict(pressure_log='pressure.csv'))
                state = job.start(manual=True, supported_test=True, steps=4, swing_advance=True)
            self.assertEqual(state['mode'], 'manual_single_swing')
            self.assertEqual(state['motor_parameter_profile'], 'P003')
            self.assertEqual(state['anchor']['coordination_profile'], 'r5_single_swing')
            self.assertIn('combined_single_swing', Path(state['log']).parts)
            self.assertNotIn('pid_variant', state)

    def test_terminal_hold_checks_session_run_and_profile_before_sending(self):
        from unittest.mock import Mock
        anchor = dict(motor_session='owned', motor_run=4, coordination_profile='r5_single_swing')
        for terminal in ('STAGE_WAIT', 'STAGE_BLOCKED'):
            for changed in ({}, {'stage_session': 'other'}, {'stage_run': 9}, {'stage_profile': 'r5_free'}):
                motor = dict(stage_session='owned', stage_run=4, state=terminal, fault_hold=False,
                             stage_profile='r5_single_swing', stage_kind='complete', stage_active=False)
                motor.update(changed)
                peer = Mock()
                peer.__enter__ = Mock(return_value=peer)
                peer.__exit__ = Mock(return_value=False)
                peer.motor_status.side_effect = [motor, dict(motor, state='CURRENT_HOLD')]
                ok, _note = board.freeze_owned_motor(anchor, board_factory=lambda: peer)
                self.assertEqual(ok, not changed)
                if changed:
                    peer.motor_action.assert_not_called()
                else:
                    peer.motor_action.assert_called_once_with('hold')

    def test_missing_task_ownership_and_pid_mixing_are_rejected(self):
        rig = SingleSwingRig()
        with self.assertRaisesRegex(Interlock, '归属'):
            ManualStaged(rig, rig.plan, rig.anchor(), rig.policy.values, rig.observe, lambda: None,
                         operator=ScriptedOperator(), clock=rig.clock, sleep=rig.sleep).run()
        self.assertFalse(rig.motion)
        with self.assertRaisesRegex(Interlock, 'PID方案'):
            self.controller(rig, ScriptedOperator(), pid_variant='three_leg_bias35')

    def test_new_profile_requires_explicit_supported_admission_and_cannot_mix_variants(self):
        for options in ({}, {'lift70': True}, {'pid_trial': True}, {'auto_advance': True}, {'biped': True}):
            request = dict(manual=True, steps=4, supported_test=True, swing_advance=True)
            request.update(options)
            if not options:
                request['supported_test'] = False
            with self.subTest(options=options), self.assertRaises(Interlock):
                job.start(**request)

    def test_capability_requires_its_own_revision_and_compatible_motor_settings(self):
        for motor in ({}, {'r5_single_swing_revision': True}, {'r5_single_swing_revision': 1}):
            with self.assertRaises(Interlock):
                board.require_single_swing_motor(motor)
        board.require_single_swing_motor(dict(r5_single_swing_revision=1, r5_single_swing_config_ready=True))

    def test_plan_loader_rejects_old_gate_topology_and_wrong_parameter_identity(self):
        from embedded_sim.r5.single_swing import adapter
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'new.csv'
            config = Path(folder)/'hardware.conf'
            config.write_text('support_gate_dwell_s=0.3\nsupport_gate_error_deg=0.5\n'
                              'support_gate_speed_deg_s=2\nsupport_gate_timeout_s=10\n')
            pairs = [('ready_for_swing', -1), ('landed_before_swing', 0), ('landed_before_swing', 3),
                     ('landed_before_swing', 1), ('complete', -1)]
            meta = dict(profile='r5_single_swing', r5_single_swing_revision=1, motor_parameter_profile='P003',
                        all_support_body_advance=False, body_advance_during_swing=True, single_leg_swings=4,
                        boundaries=[dict(kind=kind, leg=leg, after_index=(n+1)*10) for n, (kind, leg) in enumerate(pairs)],
                        rows=51, csv_sha256='reference', lift_joint_peaks_deg=[69.5]*4, geometry_details={})
            manifest = Path(str(path)+'.manifest.json')
            with patch.object(adapter, 'prepared', return_value=path), patch.object(board.motor, 'CONFIG', config):
                manifest.write_text(json.dumps(meta))
                plan = board.load_single_swing_plan()
                self.assertEqual((plan.profile, plan.motor_parameter_profile, plan.indices),
                                 ('r5_single_swing', 'P003', (10, 20, 30, 40, 50)))
                meta['motor_parameter_profile'] = 'P002'
                manifest.write_text(json.dumps(meta))
                with self.assertRaises(Interlock):
                    board.load_single_swing_plan()
                meta['motor_parameter_profile'] = 'P003'
                meta['boundaries'][0]['kind'] = 'ready_for_body'
                manifest.write_text(json.dumps(meta))
                with self.assertRaises(Interlock):
                    board.load_single_swing_plan()
