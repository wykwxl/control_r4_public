# 功能与用途：自动化回归：检查R5单足的R5_1分段CSV、等待边界和显式导出，用于板端或隔离测试环境中的功能验证。
"""Drive-board stage adapter checks; native simulation is explicit via --binary."""
import argparse
import csv
import importlib.util
from pathlib import Path
import subprocess
import shutil
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

HERE=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('staged_reference_api',HERE/'staged_adapter.py')
api=importlib.util.module_from_spec(spec);spec.loader.exec_module(api)
BINARY=None


class StageAdapterContract(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.path=Path(self.temp.name)/'stages.csv'
        groups=[('startup',-1),('settle',-1),('R5_STAGE_READY',-1),('body_shift',-1),('body_settle',-1),
                ('R5_STAGE_BEFORE_LIFT',0),('lift',0),('travel',0),('lower',0),('touchdown',0),
                ('R5_STAGE_LANDING_SETTLE',0),('R5_STAGE_LANDED',0),('done',-1)]
        self.rows=[]
        for phase,leg in groups:
            for _ in range(4):
                swing=phase in ('lift','travel','lower','touchdown')
                self.rows.append([len(self.rows)*.01,phase,leg]+[0]*48+([0,1,1,1] if swing else [1]*4))

    def tearDown(self):self.temp.cleanup()

    def write(self):
        with self.path.open('w',encoding='utf-8',newline='') as stream:
            stream.write(f'# im6014_r4_trajectory version=R5_1 schema=1 rate_hz=100 model_sha256={api.base.MODEL_SHA}\n')
            writer=csv.writer(stream);writer.writerow(api.base.HEADER);writer.writerows(self.rows)

    def test_two_motion_boundaries_and_finite_completion(self):
        self.write();meta=api.csv_details(self.path,1)
        self.assertEqual([b['kind'] for b in meta['boundaries']],['ready_for_body','body_done_before_lift','complete'])
        self.assertFalse(meta['suction_integration']);self.assertFalse(meta['sealed_feet_validated'])

    def test_reference_motion_at_gate_wrong_order_and_nonzero_feedforward_reject(self):
        for row,column,value in ((11,19,.01),(12,3,.01),(12,51,0),(24,2,3),(0,35,.5)):
            prior=self.rows[row][column];self.rows[row][column]=value;self.write()
            with self.assertRaises(RuntimeError):api.csv_details(self.path,1)
            self.rows[row][column]=prior

    def test_runtime_does_not_export_a_missing_stage_cache(self):
        with patch.object(api,'ROOT',Path(self.temp.name)),patch.object(api.subprocess,'run') as execute:
            with self.assertRaisesRegex(RuntimeError,'未发送动作'):api.prepared(1,generate=False)
            with self.assertRaisesRegex(RuntimeError,'--steps 1 --lift70.*未发送动作'):
                api.prepared(1,generate=False,lift70=True)
            execute.assert_not_called()

    def test_lift70_has_distinct_identity_and_validates_the_swing_peak_and_speed(self):
        baseline = api.context(1)
        trial = api.context(1,lift70=True)
        self.assertNotIn('lift_profile',baseline)
        self.assertEqual(trial['lift_profile'],'lift70')
        self.write()
        self.assertNotIn('lift_joint_peaks_deg',api.csv_details(self.path,1))
        with self.assertRaisesRegex(RuntimeError,'第二关节峰值'):
            api.csv_details(self.path,1,lift70=True)
        self.rows[29][4] = api.math.radians(69.5)
        self.write()
        peaks = api.csv_details(self.path,1,lift70=True)['lift_joint_peaks_deg']
        self.assertAlmostEqual(peaks[0],69.5)
        self.rows[29][20] = api.math.radians(81)
        self.write()
        api.csv_details(self.path,1)
        with self.assertRaisesRegex(RuntimeError,'80°/s'):
            api.csv_details(self.path,1,lift70=True)

    def test_failed_resume_reports_the_gate_and_measured_speed(self):
        self.rows[12][3]=.0004;self.rows[12][19]=.04
        self.write()
        with self.assertRaisesRegex(RuntimeError,r'R5_STAGE_READY.*index=11.*speed_deg_s='):
            api.csv_details(self.path,1)


class NativeStageExport(unittest.TestCase):
    def test_segmented_one_leg_and_round_are_stationary_at_all_gates(self):
        if not BINARY:self.skipTest('Explicit --binary on drive board required')
        for count,lift70 in ((1,False),(4,False),(1,True),(4,True)):
            with self.subTest(steps=count,lift70=lift70),tempfile.TemporaryDirectory() as folder:
                path=Path(folder)/'stages.csv'
                try:
                    command=[BINARY,'--headless','--check-gait','--segmented','--cycles',str(count),
                             '--hardware-trajectory',str(path)]
                    if lift70:command.append('--lift70')
                    result=subprocess.run(command,capture_output=True,text=True)
                    (Path(folder)/'planner.txt').write_text(result.stdout+'\n'+result.stderr,encoding='utf-8')
                    self.assertEqual(result.returncode,0,result.stdout+'\n'+result.stderr)
                    meta=api.csv_details(path,count,lift70=lift70)
                    self.assertEqual(len(meta['boundaries']),2*count+1)
                    if lift70:self.assertEqual(len(meta['lift_joint_peaks_deg']),count)
                    audit=[line for line in result.stdout.splitlines() if line.startswith('SEGMENT_AUDIT ')]
                    self.assertEqual(len(audit),1);api.audit_details(audit[0])
                    for gate in meta['boundaries']:
                        print('STAGE_BOUNDARY '+str(gate),flush=True)
                except Exception as error:
                    (Path(folder)/'error.txt').write_text(str(error)+'\n',encoding='utf-8')
                    evidence=Path(BINARY).resolve().parent/'Testing'/f'r5_stage_export_{count}_{time.time_ns()}'
                    shutil.copytree(folder,evidence)
                    print('R5 stage export evidence: '+str(evidence),flush=True)
                    raise


class StageClientContract(unittest.TestCase):
    def setUp(self):
        path=HERE.parents[2]/'scripts/r5_stage_control.py'
        spec=importlib.util.spec_from_file_location('stage_client_contract',path)
        self.client=importlib.util.module_from_spec(spec);spec.loader.exec_module(self.client)
        self.service=Mock();self.planner=Mock()
        self.cache=tempfile.TemporaryDirectory();self.addCleanup(self.cache.cleanup)
        self.path=Path(self.cache.name)/'stages.csv';self.planner.prepared.return_value=self.path
        Path(str(self.path)+'.manifest.json').write_text(
            '{"geometry_audit":"fixture","lift_joint_peaks_deg":[69.5,69.5,69.5,69.5]}',encoding='utf-8')
        self.service.call.return_value='OK accepted'
        self.state=dict(state='WAIT',ready=True,home_verified=True,r5_single_leg_stages_supported=True,
                        stage_control_revision=1,stage_active=False,stage_ready=False,stage_session='process',stage_run=2,stage_gate=3)
        self.service.status.return_value=self.state
        self.loader=patch.object(self.client,'load',side_effect=lambda name,path:self.planner if path.name=='staged_adapter.py' else self.service)
        self.loader.start();self.addCleanup(self.loader.stop)

    def test_start_only_reuses_cache_and_never_enables_a_service(self):
        self.client.main(['start','--steps','1','--no-watch'])
        self.planner.prepared.assert_called_once_with(1,generate=False,lift70=False)
        self.service.call.assert_called_once_with('stage-start 1 '+str(self.path))

    def test_unready_or_faulted_next_does_not_send_a_command(self):
        self.state.update(stage_active=True,stage_ready=False)
        with self.assertRaises(RuntimeError):self.client.main(['next','--no-watch'])
        self.state.update(stage_ready=True,fault_hold=True)
        with self.assertRaises(RuntimeError):self.client.main(['next','--no-watch'])
        self.service.call.assert_not_called()

    def test_next_carries_process_run_and_gate_identity(self):
        self.state.update(stage_active=True,stage_ready=True)
        self.client.main(['next','--no-watch'])
        self.service.call.assert_called_once_with('stage-next process 2 3')

    def test_prepare_checks_maintenance_idle_and_never_sends_motion(self):
        self.client.main(['prepare','--steps','4','--lift70'])
        self.service.require_preparation_idle.assert_called_once()
        self.planner.prepared.assert_called_once_with(4,generate=True,lift70=True)
        self.service.call.assert_not_called()

    def test_exiting_watch_never_sends_hold_or_stop(self):
        self.service.status.side_effect=KeyboardInterrupt
        self.assertEqual(self.client.watch(self.service),0)
        self.service.call.assert_not_called()


if __name__=='__main__':
    parser=argparse.ArgumentParser(add_help=False);parser.add_argument('--binary');args,rest=parser.parse_known_args()
    BINARY=args.binary;unittest.main(argv=[sys.argv[0],*rest])
