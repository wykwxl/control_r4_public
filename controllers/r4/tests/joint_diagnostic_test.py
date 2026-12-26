# 功能与用途：自动化回归：检查控制器的指定关节释放锁回的客户端契约，用于板端或隔离测试环境中的功能验证。
"""Manual-release client contracts. Mock backend only; no serial access."""
import argparse
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('joint_diag', ROOT/'diagnostics/r4_joint_diagnostic.py')
diag = importlib.util.module_from_spec(spec);spec.loader.exec_module(diag)


class JointClientTest(unittest.TestCase):
    def test_shared_diagnostic_output_without_backend(self):
        state = dict(released_joints=[j == 5 for j in range(16)],
                     q_deg=[1.] * 16, release_delta_deg=[-.5] * 16, torque_nm=[0.] * 16)
        with tempfile.TemporaryDirectory() as folder:
            for family in ('r4', 'r5'):
                with self.subTest(family=family):
                    path = ROOT / 'diagnostics' / f'{family}_joint_diagnostic.py'
                    spec = importlib.util.spec_from_file_location(f'{family}_diag', path)
                    module = importlib.util.module_from_spec(spec)
                    spec.loader.exec_module(module)
                    record = Path(folder) / f'{family}.json'
                    module.write_record(record, {'outcome': 'pending'})
                    module.write_record(record, state)
                    self.assertEqual(json.loads(record.read_text(encoding='utf-8')), state)
                    self.assertFalse(record.with_suffix('.json.tmp').exists())
                    with contextlib.redirect_stdout(io.StringIO()) as output:
                        module.show(state)
                    self.assertIn('J6（右前J2）实际=+1.000°', output.getvalue())
                    self.assertIn('相对本次释放=-0.500°', output.getvalue())

    def stage(self):
        temp = tempfile.TemporaryDirectory();self.addCleanup(temp.cleanup)
        root = Path(temp.name);config = root/'runtime/R4_1/hardware.conf'
        config.parent.mkdir(parents=True);config.write_bytes(b'keep exact calibration bytes\r\n')
        state = dict(shared_r4_backend=True, support_control_revision=8, runtime_fault_hold_supported=True, joint_release_supported=True, joint_release_ready=True,
                     foc_confirmed=True, foc_ready=16, config=str(config), target_deg=[1.]*16, q_deg=[.9]*16,
                     released_joints=[False]*16, relocking_joints=[False]*16,
                     release_delta_deg=[0.]*16, torque_nm=[0.]*16, wire_kp=[30.]*16, wire_kd=[.6]*16,
                     torque_command_nm=[0.]*16, state='WAIT', joint_request_id=0, manual_applied_request_id=0)
        api = Mock(status=Mock(return_value=state))
        def apply(text):
            action, *values = text.split()
            indices = range(16) if values == ['all'] else [int(v)-1 for v in values]
            state.update(joint_request_id=7, manual_applied_request_id=7)
            for j in indices:
                state['released_joints'][j] = action == 'release'
                state['wire_kp'][j] = 0 if action == 'release' else 30.
                state['wire_kd'][j] = 0 if action == 'release' else .6
            state['state'] = 'MANUAL_RELEASE' if any(state['released_joints']) else 'MANUAL_HOLD'
            return 'OK manual_id=7; applied'
        api.call.side_effect = apply
        return root, config, api

    def test_joint_selection_is_integer_distinct_and_has_no_angles(self):
        for number in range(1,17):self.assertEqual(diag.joint_index('j'+str(number)),number-1)
        self.assertEqual(diag.selection('release',['J2','j4']),([1,3],'2 4'))
        self.assertEqual(diag.selection('lock',['all']),(list(range(16)),'all'))
        for values in (['J0'],['J17'],['J1','J1'],['J1','60'],['all'],['J1.5']):
            with self.assertRaises(RuntimeError):diag.selection('release',values)

    def test_only_release_request_sent_and_calibration_unchanged(self):
        root, config, api = self.stage();before = config.read_bytes()
        with patch.object(diag,'ROOT',root),patch.object(diag,'client',return_value=api):
            self.assertEqual(diag.main(['release','J2','J4']),0)
        api.call.assert_called_once_with('release 2 4')
        self.assertEqual(config.read_bytes(),before)
        records=list((root/'logs/diagnostics/joints').glob('*.json'));self.assertEqual(len(records),1)
        saved=json.loads(records[0].read_text(encoding='utf-8'))
        self.assertEqual(saved['joints'],[2,4]);self.assertEqual(saved['outcome'],'applied')
        self.assertFalse(saved['external_hand_force_measured'])
        self.assertEqual(saved['final_target_deg'],[1.]*16)
        self.assertEqual(saved['released_joints'],[i in (1,3) for i in range(16)])

    def test_lock_all_is_explicit_and_does_not_send_home(self):
        root, _, api = self.stage();api.status.return_value['released_joints'][0]=True
        with patch.object(diag,'ROOT',root),patch.object(diag,'client',return_value=api):
            self.assertEqual(diag.main(['lock','all']),0)
        api.call.assert_called_once_with('lock all')

    def test_busy_old_or_wrong_backend_never_receives_release(self):
        for changes in ({'joint_release_ready':False},{'joint_release_supported':False},{'home_angle_limits_disabled':True},
                        {'foc_ready':15},{'target_deg':[0.]},{'released_joints':[]},{'fault_hold':True,'fault_reason':'CH1 unavailable'}):
            root, _, api = self.stage();api.status.return_value.update(changes)
            with self.subTest(changes=changes),patch.object(diag,'ROOT',root),patch.object(diag,'client',return_value=api):
                with self.assertRaises(RuntimeError):diag.main(['release','J1'])
                api.call.assert_not_called()

    def test_waits_for_applied_frame_not_just_command_acceptance(self):
        root, _, api=self.stage();state=api.status.return_value
        pending=dict(state,joint_request_id=7,manual_applied_request_id=6)
        done=dict(state,joint_request_id=7,manual_applied_request_id=7,released_joints=[True]+[False]*15)
        api.status.side_effect=[pending,done]
        with patch.object(diag.time,'sleep'):
            result=diag.await_applied(api,7,'release',[0],root=root,backend_log=None)
        self.assertIs(result,done);api.call.assert_not_called()

    def test_backend_abort_reason_survives_missing_socket(self):
        root, _, api=self.stage();path=root/'logs/hardware/R4_1/run.csv.session.txt';path.parent.mkdir(parents=True)
        path.write_text('state=MANUAL_RELEASE\noutcome=aborted\nabort_reason=J2: feedback timeout/CRC failure\n',encoding='utf-8')
        api.status.side_effect=FileNotFoundError(2,'No such file or directory')
        with self.assertRaisesRegex(diag.BackendUnavailable,'feedback timeout') as caught:
            diag.await_applied(api,7,'release',[0],root=root,backend_log='logs/hardware/R4_1/run.csv')
        self.assertEqual(caught.exception.summary['outcome'],'aborted');api.call.assert_not_called()

    def test_lost_connection_never_auto_locks_or_stops(self):
        root, _, api=self.stage();api.status.side_effect=ConnectionRefusedError()
        with self.assertRaisesRegex(diag.BackendUnavailable,'无法确认'):
            diag.await_applied(api,7,'release',[0],root=root,backend_log='logs/hardware/R4_1/deleted.csv')
        api.call.assert_not_called()


if __name__ == '__main__':unittest.main()
