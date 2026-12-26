# 功能与用途：用虚拟电机和内存继电器检查自由选腿的跨轮动作与气路许可。
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch, Mock

from fixture import Rig
from test_manual_sequence import ScriptedOperator
from coordination import free_cli, free_plan
from coordination.free_plan import FreePlan, parse_keys
from coordination.manual_control import ManualStaged, manual_program
from coordination.sequence import IDS, Interlock


class RegisteredFreeReferences(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.original = free_plan.CACHE
        self.entries = json.loads((free_plan.planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']['entries']
        for target, name, value in ((free_plan, 'CACHE', self.root),
                                    (free_plan, 'motor_plan_limits', Mock(return_value=((.3, .5, 2., 10.), 'test')))):
            mock = patch.object(target, name, value)
            mock.start()
            self.addCleanup(mock.stop)

    def copy_entry(self, keys):
        folder = self.root/self.entries[keys]['folder']
        folder.mkdir()
        for name in ('manifest.json', 'reference.csv'):
            (folder/name).write_bytes((self.original/folder.name/name).read_bytes())
        return folder

    def test_previous_v3_is_for_one_round_only_and_never_overrides_current(self):
        request = parse_keys('1w', '15-standard')
        path, identity = free_plan.cache_identity(request)
        baseline = json.loads((free_plan.planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']
        old = dict(identity, **baseline['previous_reader_20261217_v3'])
        previous = self.root/free_plan.cache_key(old)
        previous.mkdir()
        self.assertEqual(free_plan.select_reference(request), (previous, old, None))
        double = parse_keys('1w', '15-standard', motor_cycles=2)
        self.assertEqual(free_plan.select_reference(double)[0], free_plan.cache_identity(double)[0])
        path.mkdir()
        self.assertEqual(free_plan.select_reference(request), (path, identity, None))

    def test_b3_cache_keeps_its_identity_and_damage_is_not_masked(self):
        baseline = json.loads((free_plan.planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']
        req = parse_keys('1w', '30-standard', motor_cycles=2)
        path, identity = free_plan.cache_identity(req)
        b3 = dict(identity, **baseline['previous_reader_b3'])
        folder = self.root/free_plan.cache_key(b3)
        folder.mkdir()
        (self.root/free_plan.cache_key(dict(identity, **baseline['previous_reader_b2']))).mkdir()
        self.assertEqual(free_plan.select_reference(req), (folder, b3, None))
        with self.assertRaises(RuntimeError):
            free_plan.load_plan(req)
        path.mkdir()
        self.assertEqual(free_plan.select_reference(req), (path, identity, None))

    def test_b2_cache_is_preferred_over_older_references_but_not_current(self):
        baseline = json.loads((free_plan.planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']
        req = parse_keys('2w', '30-optimized', motor_cycles=4)
        path, identity = free_plan.cache_identity(req)
        previous = dict(identity, **baseline['previous_reader_b2'])
        folder = self.root/free_plan.cache_key(previous)
        folder.mkdir()
        (self.root/free_plan.cache_key(dict(identity, **baseline['previous_reader_stick016']))).mkdir()
        self.assertEqual(free_plan.select_reference(req), (folder, previous, None))
        with self.assertRaises(RuntimeError):
            free_plan.load_plan(req)
        path.mkdir()
        self.assertEqual(free_plan.select_reference(req), (path, identity, None))

    def test_stick016_keeps_its_identity_and_does_not_mask_damage(self):
        baseline = json.loads((free_plan.planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']
        request = parse_keys('2w','30-optimized',motor_cycles=4)
        path, identity = free_plan.cache_identity(request)
        previous = dict(identity, **baseline['previous_reader_stick016'])
        folder = self.root/free_plan.cache_key(previous)
        folder.mkdir()
        older = self.root/free_plan.cache_key(dict(identity, **baseline['previous_reader_20261218_fr4']))
        older.mkdir()
        self.assertNotEqual(previous['servo_sha256'], identity['servo_sha256'])
        self.assertEqual(free_plan.select_reference(request), (folder, previous, None))
        with self.assertRaises(RuntimeError):
            free_plan.load_plan(request)
        path.mkdir()
        self.assertEqual(free_plan.select_reference(request), (path, identity, None))

    def test_fr4_only_for_retimed_exports_and_never_with_unknown_servo(self):
        baseline = json.loads((free_plan.planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']
        for variant, expected in [('15-optimized','527eebfd7ae4f059182c'), ('30-optimized','529fb2100f8da0c240ac')]:
            request = parse_keys('2w', variant, motor_cycles=4)
            path, identity = free_plan.cache_identity(request)
            old = dict(identity, **baseline['previous_reader_20261218_fr4'])
            self.assertEqual(free_plan.cache_key(old), expected)
            prev = self.root/expected
            prev.mkdir()
            self.assertEqual(free_plan.select_reference(request), (prev, old, None))
            changed = dict(identity, servo_sha256='0'*64)
            with patch.object(free_plan, 'cache_identity', return_value=(path, changed)):
                self.assertEqual(free_plan.select_reference(request), (path, changed, None))
            path.mkdir()
            self.assertEqual(free_plan.select_reference(request), (path, identity, None))

    def test_previous_motor_cycles_exclude_only_the_two_retimed_exports(self):
        baseline = json.loads((free_plan.planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']
        reused = 0
        for variant, keys in free_plan.planner.V3_KEYS.items():
            for key in keys:
                if key[-1] not in 'ws':
                    continue
                for cycles in (2, 4):
                    request = parse_keys(key, variant, motor_cycles=cycles)
                    current, identity = free_plan.cache_identity(request)
                    old = dict(identity, **baseline['previous_reader_20261218_cycles'])
                    previous = self.root/free_plan.cache_key(old)
                    previous.mkdir()
                    if key == '2w' and cycles == 4 and variant.endswith('-optimized'):
                        self.assertEqual(free_plan.select_reference(request), (current, identity, None))
                        with self.assertRaisesRegex(RuntimeError, f'prepare {variant} 2w --cycles 4'):
                            free_plan.load_plan(request)
                    else:
                        self.assertEqual(free_plan.select_reference(request), (previous, old, None))
                        reused += 1
                    current.mkdir()
                    self.assertEqual(free_plan.select_reference(request), (current, identity, None))
        self.assertEqual(reused, 34)

    def test_cli_checks_all_registered_inputs_without_build_or_live_io(self):
        for keys in free_plan.BASELINE_KEYS:
            self.copy_entry(keys)

        def native_check(command, **kwargs):
            self.assertEqual(command[:2], [str(free_plan.motor.BINARY), 'free-check'])
            folder = Path(command[command.index('--trajectory')+1]).parent
            manifest = json.loads((folder/'manifest.json').read_bytes())
            self.assertEqual(command[-2:], ['--round-starts', ''.join(map(str, manifest['identity']['round_starts']))])
            return Mock(returncode=0, stdout=json.dumps(manifest['reference']), stderr='')

        with patch.object(free_plan.subprocess, 'run', side_effect=native_check) as native, \
                patch.object(free_plan, 'prepare') as prepare, \
                patch.object(free_plan.planner, 'require_binary') as build, patch('coordination.board.Board.installed') as board:
            self.assertEqual(free_cli.main(['check-baseline']), 0)
        self.assertEqual(native.call_count, 9)
        prepare.assert_not_called()
        board.assert_not_called()
        build.assert_not_called()

    def test_native_disagreement_stops_at_first_reference(self):
        self.copy_entry('1w')
        bad = Mock(returncode=0, stdout='{"rows":1,"boundaries":[0]}', stderr='')
        with patch.object(free_plan.subprocess, 'run', return_value=bad) as native:
            with self.assertRaisesRegex(Interlock, '等待点不一致'):
                free_cli.main(['check-baseline'])
            native.assert_called_once()

    def test_exact_request_only_and_reader_must_match(self):
        folder = self.copy_entry('1w')
        self.assertEqual(Path(free_plan.load_plan(parse_keys('W')).path).parent, folder)
        for keys in ('2w', '4a', '4d', '1w1w'):
            with self.assertRaises(RuntimeError):
                free_plan.load_plan(parse_keys(keys))
        with patch.object(free_plan.planner, 'source_identity', return_value='0'*64):
            with self.assertRaisesRegex(Interlock, '未登记'):
                free_plan.load_plan(parse_keys('1w'))

    def test_corrupted_current_reference_never_falls_back(self):
        self.copy_entry('1w')
        request = parse_keys('1w')
        current, _ = free_plan.cache_identity(request)
        current.mkdir()
        with self.assertRaisesRegex(RuntimeError, '身份异常'):
            free_plan.load_plan(request)

    def test_invalid_original_is_not_relabelled_or_replaced(self):
        folder = self.copy_entry('1w')
        request = parse_keys('1w')
        with patch.object(free_plan.motor, 'BINARY', Path(__file__)), \
                patch.object(free_plan.motor, 'require_preparation_idle'), \
                patch.object(free_plan.subprocess, 'run', return_value=Mock(stdout='{"free_stage_revision":1}')), \
                patch.object(free_plan, 'check_native') as native, patch.object(free_plan.planner, 'require_binary') as build:
            self.assertEqual(free_plan.prepare(request), folder/'reference.csv')
            native.assert_called_once()
            for filename in ('manifest.json', 'reference.csv'):
                path = folder/filename
                data = path.read_bytes()
                path.write_bytes(data+b' ')
                with self.assertRaises(RuntimeError):
                    free_plan.load_plan(request)
                with self.assertRaises(RuntimeError):
                    free_plan.prepare(request)
                self.assertEqual(path.read_bytes(), data+b' ')
                path.write_bytes(data)
            build.assert_not_called()
            self.assertEqual(list(self.root.iterdir()), [folder])


class FreeRig(Rig):
    def __init__(self, request=None):
        super().__init__()
        request = request or parse_keys('2w4s')
        boundaries = tuple(range(10, 10*(len(request.order)+2), 10))
        self.plan = FreePlan(self.plan.path, self.plan.sha, boundaries, boundaries[-1]+1, .3, .5, 2., 10.,
                             self.plan.geometry, request=request)

    def motor_action(self, command):
        m = self.m
        v3 = self.plan.request.variant is not None
        start = 'free-v3-start' if v3 else 'free-start'
        starts = ''.join(map(str, self.plan.round_starts))
        if command == f'{start} {starts} {self.plan.path}' and m['state'] == 'WAIT':
            m['free_v3_active'] = v3
            m.update(state='BRIDGE', stage_active=True, stage_mode=True, stage_profile='r5_free',
                     stage_run=m['stage_run']+1, version='R5_1', trajectory_path=self.plan.path,
                     requested_steps=self.plan.steps, samples=self.plan.rows)
        elif command == f"free-next {m['stage_session']} {m['stage_run']} {m['stage_gate']}" and m['stage_ready']:
            m.update(state='CSV', stage_ready=False, stage_waiting=False)
        else:
            raise AssertionError(command)
        self.motion.append(command)
        self.entered = self.t
        return 'OK fixture'

    def motor_status(self):
        m = self.m
        if m['stage_active'] and not m['stage_waiting'] and self.t-self.entered >= .65:
            gate = m['stage_gate']+1
            count = gate-1
            complete = count == self.plan.steps
            phase = 'done' if complete else self.plan.request.ready_phase if count == 0 else self.plan.request.landed_phase
            kind = 'complete' if complete else 'ready_for_swing' if count == 0 else 'landed_before_swing'
            index = self.plan.indices[count]
            m.update(state='STAGE_WAIT', stage_gate=gate, stage_kind=kind, source_phase=phase,
                     index=index, stage_leg=self.plan.order[count-1] if 0<count<self.plan.steps else -1,
                     stage_next_leg=-1 if complete else self.plan.order[count], completed_steps=count,
                     stage_active=not complete, stage_waiting=not complete, source_samples_sent=index+1)
            self.entered = self.t
        if m['stage_waiting']:
            elapsed = self.t-self.entered
            m.update(gate_reason='stable_dwell', gate_stable_s=elapsed, stage_ready=elapsed>=.5)
        if m['stage_kind'] == 'complete' and self.t-self.entered >= .5:
            m.update(state='STAGE_COMPLETE', motion_completed=True)
        return copy.deepcopy(m)


class FreeControl(unittest.TestCase):
    def controller(self, rig, operator):
        return ManualStaged(rig, rig.plan, rig.anchor(), rig.policy.values, rig.observe, lambda: None,
                            operator=operator, clock=rig.clock, sleep=rig.sleep)

    def test_turn_macros_and_direction_permits_match_the_keyboard(self):
        request = parse_keys('2W4s3a4d')
        self.assertEqual(request.round_starts, (1,3,2)+(0,)*8+(3,)+(0,)*8)
        self.assertEqual(request.commands, ('forward','backward')+('left',)*9+('right',)*9)
        for key in ('1s','2a','3d','','2','ww2','a'*8):
            with self.subTest(key=key), self.assertRaises(Interlock):
                parse_keys(key)

    def test_two_complete_rounds_follow_their_selected_leg_order_and_pressure(self):
        rig, operator = FreeRig(), ScriptedOperator()
        self.controller(rig, operator).run()
        self.assertEqual(rig.plan.order, (1,2,0,3,3,1,2,0))
        self.assertEqual(operator.completed_steps, list(range(26)))
        self.assertEqual(rig.motion, [f'free-start 13 {rig.plan.path}']+
                         [f'free-next fixture-motor 5 {gate}' for gate in range(1,9)])
        expected = [('prepare', list(IDS))]
        for sid in (12,16,4,8,8,12,16,4):
            expected.extend((('release',[sid]), ('attach',[sid])))
        self.assertEqual(rig.air, expected)
        program = manual_program(8, free_order=rig.plan.order)
        self.assertEqual([step['cup_id'] for step in program[2:] if step['kind']=='release'], [12,16,4,8,8,12,16,4])
        self.assertEqual(rig.phases[-1], 'COMPLETE')

    def test_v3_turn_size_and_distinct_cache(self):
        self.assertEqual(parse_keys('3a','15-standard').round_starts, (2,)*6)
        self.assertEqual(parse_keys('D','30-standard').round_starts, (0,)*3)
        paths = set()
        with tempfile.TemporaryDirectory() as tmp, patch.object(free_plan, 'CACHE', Path(tmp)):
            for variant in (None, *free_plan.planner.V3_KEYS):
                request = parse_keys('1w', variant)
                path, identity = free_plan.cache_identity(request)
                paths.add(path)
                if variant:
                    self.assertEqual(identity['speed_cap_deg_s'], 90)
                    self.assertEqual(free_plan.select_reference(request), (path, identity, None))
        self.assertEqual(len(paths), 5)
        for key, variant in [('2w4s','15-standard'), ('3a','30-standard'), ('4s','15-optimized'),
                             ('1d','30-optimized'), ('1w','10-optimized'), ('4a','15-standard')]:
            with self.assertRaises(Interlock):
                parse_keys(key, variant)

    def test_motor_cycles_repeat_one_direction_and_first_leg(self):
        for key, variant, leg, direction in (('2w','15-optimized',1,'forward'), ('4s','30-standard',3,'backward')):
            paths = set()
            for count in (1, 2, 4):
                request = parse_keys(key, variant, motor_cycles=count)
                self.assertEqual(request.commands, (direction,)*count)
                self.assertEqual(request.round_starts, (leg,)*count)
                self.assertEqual(len(request.order), 4*count)
                self.assertEqual(request.translation, direction if count > 1 else None)
                paths.add(free_plan.cache_identity(request)[0])
            self.assertEqual(len(paths), 3)
        for key, variant, count in [('1a','15-standard',2), ('1d','30-standard',4), ('1w',None,2),
                                    ('4s','30-optimized',4), ('1w','15-standard',3), ('1w','15-standard',True)]:
            with self.assertRaises(Interlock):
                parse_keys(key, variant, motor_cycles=count)

    def test_v3_requires_task_specific_native_support(self):
        request = parse_keys('w', '15-optimized')
        for state in ({}, {'free_v3_revision':1}, {'free_v3_revision':1,'free_v3_config_ready':False}):
            with self.assertRaises(Interlock):
                free_plan.require_motor(dict(free_stage_revision=1, **state), request)
        free_plan.require_motor(dict(free_stage_revision=1,free_v3_revision=1,free_v3_config_ready=True),request)

    def test_v3_uses_original_manual_gates_and_stops_on_wrong_gains(self):
        rig, operator = FreeRig(parse_keys('1w','15-optimized')), ScriptedOperator()
        self.controller(rig, operator).run()
        self.assertEqual(rig.motion[0], 'free-v3-start 0 '+rig.plan.path)
        self.assertEqual(operator.completed_steps, list(range(14)))
        rig = FreeRig(parse_keys('1w','30-standard'))
        def wrong_gains(_control, step):
            if step == 2:
                rig.m['free_v3_active'] = False
        with self.assertRaisesRegex(Interlock,'实际PD档'):
            self.controller(rig, ScriptedOperator(before=wrong_gains)).run()
        self.assertEqual(rig.air, [('prepare', list(IDS))])

    def test_wrong_next_leg_stops_before_venting(self):
        rig = FreeRig()

        def swap(_control, step):
            if step == 2:
                rig.m['stage_next_leg'] = 0

        with self.assertRaisesRegex(Interlock, '等待点、腿序'):
            self.controller(rig, ScriptedOperator(before=swap)).run()
        self.assertEqual(rig.air, [('prepare', list(IDS))])
