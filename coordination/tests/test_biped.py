# 功能与用途：自动化回归：检查联合控制的双足人工放行、双杯事务和故障清理，用于板端或隔离测试环境中的功能验证。
"""Board-only independent pair workflow and cleanup contracts; memory backends."""
from contextlib import redirect_stdout
from dataclasses import replace
from io import StringIO
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import uuid

from biped_fixture import AutoOperator, BipedRig
from coordination import biped_cli, job
from coordination.biped_control import BipedOperatorGate, biped_program
from coordination.board import freeze_owned_motor


class BipedCombined(unittest.TestCase):
    def test_check_and_start_expose_selected_angles(self):
        plan = replace(BipedRig().plan, lift_deg=60, swing_deg=25)
        options = ['--cycles', '2', '--lift-angle-deg', '60']
        with patch.object(biped_cli, 'load_plan', return_value=plan) as load, redirect_stdout(StringIO()) as out:
            self.assertEqual(biped_cli.main(['check', *options, '--cache-only']), 0)
            result = json.loads(out.getvalue())
            self.assertEqual((result['j2_lift_deg'], result['j1_swing_deg']), (60, 25))
        load.assert_called_once_with(2, lift_deg=60, swing_deg=25, timing=None)
        state = dict(mode='manual_biped', j2_lift_deg=60, j1_swing_deg=25)
        with patch.object(job, 'start', return_value=state) as start, \
                redirect_stdout(StringIO()) as out:
            self.assertEqual(biped_cli.main(['manual-start', *options, '--supported-test', '--json']), 0)
            self.assertEqual(json.loads(out.getvalue()), state)
        start.assert_called_once_with(manual=True, supported_test=True, biped=True, cycles=2, lift_deg=60, swing_deg=25,
                                      biped_timing=None)
        with patch.object(biped_cli, 'load_plan') as load, self.assertRaisesRegex(ValueError, '已合并'):
            biped_cli.main(['check', *options, '--j1-swing-deg', '40', '--cache-only'])
        load.assert_not_called()

    def test_start_rejects_a_different_angle_before_preflight(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(job, 'run_dir', return_value=Path(folder)), \
                patch.object(job, 'ROOT', Path(folder)), patch.object(job, 'installed_board') as board:
            for plan in (BipedRig().plan, replace(BipedRig().plan, lift_deg=60)):
                with self.assertRaisesRegex(RuntimeError, 'J2抬腿或J1摆动幅值不符'):
                    job.start(plan_loader=lambda: plan, manual=True, supported_test=True,
                              biped=True, lift_deg=60, swing_deg=25)
            board.assert_not_called()

    def test_two_cycle_four_group_sequence_has_fourteen_explicit_operator_steps(self):
        rig, operator = BipedRig(), AutoOperator()
        control = rig.controller(operator)
        control.run()
        self.assertTrue(operator.done)
        self.assertEqual(operator.steps, list(range(14)))
        self.assertEqual(operator.completed_steps, list(range(14)))
        self.assertEqual(rig.air, [('prepare', [4, 8, 12, 16]), ('release', [4, 8]), ('attach', [4, 8]),
                                   ('release', [12, 16]), ('attach', [12, 16]), ('release', [4, 8]), ('attach', [4, 8]),
                                   ('release', [12, 16]), ('attach', [12, 16])])
        self.assertEqual(sum(c.startswith('biped-next ') for c in rig.motion), 4)
        self.assertNotIn('hold', rig.motion)
        self.assertEqual(rig.relay.coils, [True]*4+[False]*4)
        self.assertEqual(rig.m['state'], 'STAGE_COMPLETE')
        self.assertEqual(rig.m['source_samples_sent'], 1700)

    def test_g2_preserves_four_group_workflow_with_new_boundaries(self):
        rig, operator = BipedRig(timing='g2'), AutoOperator()
        with self.assertRaisesRegex(RuntimeError, '新版G2'):
            rig.plan.require_motor_timing(dict(rig.m, biped_stage_revision=2))
        rig.controller(operator).run()
        self.assertEqual(rig.plan.indices, (299, 749, 1199, 1649, 2099))
        self.assertEqual(operator.completed_steps, list(range(14)))
        self.assertEqual(rig.motion[0], 'biped-start-g2 2 '+rig.plan.path)
        self.assertEqual(sum(c.startswith('biped-next ') for c in rig.motion), 4)
        self.assertEqual(rig.m['source_samples_sent'], 2100)

    def test_second_cup_not_released_blocks_the_first_moving_group(self):
        rig, operator = BipedRig(), AutoOperator()
        rig.on_gas = lambda action, group: rig.pressure_override.update({8: -5.}) if action == 'release' else None
        with self.assertRaises(RuntimeError):
            rig.controller(operator).run()
        self.assertFalse(any(c.startswith('biped-next ') for c in rig.motion))
        self.assertTrue(rig.stage.fault)

    def test_support_data_failure_during_motion_prevents_next_group(self):
        rig, operator = BipedRig(), AutoOperator()
        rig.on_motor = lambda command: rig.forced_invalid.add(12) if command.startswith('biped-next ') else None
        with self.assertRaises(RuntimeError):
            rig.controller(operator).run()
        self.assertEqual(sum(c.startswith('biped-next ') for c in rig.motion), 1)
        self.assertNotIn(('release', [12, 16]), rig.air)

    def test_confirmed_soft_cup_pressure_excursions_do_not_restore_old_numeric_hold_gate(self):
        rig, operator = BipedRig(), AutoOperator()
        def disturb(command):
            if command.startswith('biped-next '):
                for sid in rig.stage.snapshot(rig.readings)['release_ids']:
                    rig.pressure_override[sid] = -4.
        def restore(action, _group):
            if action == 'attach':
                rig.pressure_override.clear()
        rig.on_motor, rig.on_gas = disturb, restore
        rig.controller(operator).run()
        self.assertTrue(operator.done)
        self.assertIsNone(rig.stage.fault)

    def test_operator_ack_is_once_and_records_human_statement_as_unmeasured(self):
        with tempfile.TemporaryDirectory() as folder:
            journal = SimpleNamespace(directory=Path(folder), state=dict(job=uuid.uuid4().hex, cycles=2), publish=Mock())
            gate = BipedOperatorGate(journal, clock=lambda: 100.)
            gate.begin(3)
            gate.offer(True, '')
            current = journal.state['manual']
            request = dict(action='advance', job=journal.state['job'], step=3, offer=current['offer'],
                           request_id=uuid.uuid4().hex, sent_at=100.)
            self.assertTrue(gate.handle(request)['accepted'])
            evidence = current['operator_confirmation']
            self.assertEqual(evidence['source'], 'operator_enter')
            self.assertFalse(evidence['measured'])
            self.assertIn('脱附', evidence['statement'])
            self.assertFalse(gate.handle(request)['accepted'])

    def test_final_pair_settling_can_be_frozen_even_after_source_active_is_false(self):
        rig = BipedRig()
        anchor = rig.anchor()
        rig.m.update(stage_run=anchor['motor_run'], stage_profile='r5_biped', state='STAGE_WAIT',
                     stage_kind='complete', stage_active=False)
        ok, _ = freeze_owned_motor(anchor, board_factory=lambda: rig)
        self.assertTrue(ok)
        self.assertEqual(rig.m['state'], 'CURRENT_HOLD')

    def test_biped_journal_fault_holds_motor_and_cancels_only_pair_permission_without_output_writes(self):
        rig = BipedRig()
        anchor = rig.anchor()
        rig.motor_action(f'biped-start 2 {rig.plan.path}')
        rid = uuid.uuid4().hex
        rig.gas_action('prepare', [4, 8, 12, 16], rig.gas_status(), rid)
        before = list(rig.relay.writes)
        with tempfile.TemporaryDirectory() as folder, patch('coordination.biped_board.BipedBoard') as factory:
            factory.return_value = rig
            factory.installed.return_value = rig
            directory = Path(folder)
            journal = job.Journal(directory, dict(job=uuid.uuid4().hex, phase='FAULT', active=True, mode='manual_biped',
                                                motor_requested=True, suction_requests=[rid], log=str(directory/'log.jsonl')))
            journal.terminal('FAULT', 'injected failure', anchor, cleanup=True)
            self.assertTrue(journal.state['hold_checked'])
            self.assertTrue(journal.state['suction_retired'])
            self.assertEqual(rig.relay.writes, before)
            self.assertEqual(rig.m['state'], 'CURRENT_HOLD')
            self.assertFalse(rig.stage.active)

    def test_program_cycles_and_group_confirmation_order(self):
        for cycles, expected in ((2, 14), (4, 26), (8, 50)):
            program = biped_program(cycles)
            self.assertEqual(len(program), expected)
            self.assertEqual([p['group'] for p in program if p['kind'] == 'swing'], ['A', 'B']*cycles)
            self.assertTrue(all(p['human_confirmation'] for p in program[2:]))


if __name__ == '__main__':
    unittest.main()
