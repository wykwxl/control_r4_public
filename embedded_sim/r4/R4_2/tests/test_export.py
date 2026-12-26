# 功能与用途：自动化回归：检查控制器的R4_2硬件参考导出的格式、身份和阶段，用于板端或隔离测试环境中的功能验证。
"""Compare the integrated adapter against the uploaded, independently saved reference."""
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

BINARY=Path(sys.argv.pop(1)).resolve()
SOURCE=Path(__file__).resolve().parents[1]
PROJECT=SOURCE.parents[2]
BACKWARD='--backward' in sys.argv
if BACKWARD:sys.argv.remove('--backward')
PROFILE=SOURCE/('backward_position_profile' if BACKWARD else 'position_profile')
REFERENCE='backward_V1_position_commands_100hz.csv' if BACKWARD else 'frozen_C_position_commands_100hz.csv'

class ExportTest(unittest.TestCase):
    def export(self,out,cycles=None):
        command=[str(BINARY),'--hardware-trajectory',str(out)]
        if cycles is not None:command+=['--cycles',str(cycles)]
        result=subprocess.run(command,capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)
        with out.open() as stream:
            identity=stream.readline();rows=list(csv.DictReader(stream))
        return identity,rows
    def test_uploaded_positions_analytic_velocity_and_shared_model(self):
        with tempfile.TemporaryDirectory(prefix='r4_2-export-',dir=BINARY.parent) as temporary:
            out=Path(temporary)/'gait.csv';identity,rows=self.export(out)
            with (PROFILE/'reference'/REFERENCE).open() as stream:
                original=list(csv.DictReader(stream))
            names=[name.removesuffix('_q_target_rad') for name in original[0] if name.endswith('_q_target_rad')]
            model_hash=hashlib.sha256((SOURCE.parent/'models/climb_robot_r4_torque20.xml').read_bytes()).hexdigest()
            self.assertIn('version=R4_2 schema=1 rate_hz=100 model_sha256='+model_hash,identity)
            self.assertEqual(len(original),5900);self.assertEqual(len(rows),5901);self.assertEqual(len(rows[0]),55)
            maximum=0
            for tick,row in enumerate(rows):
                self.assertAlmostEqual(float(row['t_s']),tick*.01,places=12)
                for j,name in enumerate(names):
                    q=float(row[name+'_q_cmd_rad']);dq=float(row[name+'_dq_cmd_rad_s'])
                    self.assertTrue(math.isfinite(q) and math.isfinite(dq))
                    if tick<5900:
                        difference=abs(q-float(original[tick][name+'_q_target_rad']))
                        maximum=max(maximum,difference);self.assertLessEqual(difference,1e-12)
                    self.assertEqual(float(row[name+'_tau_ff_nm']),0)
                    if j%4==3:self.assertEqual((q,dq),(0,0))
                    if j%4==2:
                        j1=names[j-2];self.assertAlmostEqual(q,-.9*float(row[j1+'_q_cmd_rad']),places=12)
                    if 0<tick<5900:
                        numeric=(float(rows[tick+1][name+'_q_cmd_rad'])-float(rows[tick-1][name+'_q_cmd_rad']))/.02
                        self.assertLess(abs(dq-numeric),.001)
                weights=[float(row[leg+'_support']) for leg in ('front_left','front_right','rear_left','rear_right')]
                moving=any(word in row['phase'] for word in ('LIFT','ADVANCE','LOWER'))
                self.assertEqual(weights,([0,1,1,0] if row['phase'].startswith('A_') else [1,0,0,1]) if moving else [1,1,1,1])
            self.assertEqual(rows[-1]['phase'],'COMPLETE_HOLD')
            self.assertEqual([float(rows[-1][name+'_dq_cmd_rad_s']) for name in names],[0]*16)
            self.assertAlmostEqual(max(abs(float(r[names[j]+'_q_cmd_rad'])) for r in rows for j in (0,4,8,12)),math.radians(40),places=12)
            manifest=json.loads(Path(str(out)+'.manifest.json').read_text())
            self.assertTrue(manifest['endpoint_included']);self.assertEqual(manifest['period_s'],7)
            self.assertEqual(manifest['model_sha256'],model_hash);self.assertFalse(manifest['hardware_approved'])
            self.assertNotEqual(manifest['source_model_sha256'],model_hash)
            if BACKWARD:
                self.assertEqual(manifest['profile'],'BACKWARD_V1_J140_A090_J4_HOME_HOLD')
                self.assertEqual(manifest['direction'],'backward')
                with (SOURCE/'position_profile/reference/frozen_C_position_commands_100hz.csv').open() as stream:
                    forward=list(csv.DictReader(stream))
                for tick,row in enumerate(original):
                    for j in (1,3,5,7,9,11,13,15):
                        field=names[j]+'_q_target_rad'
                        self.assertEqual(float(row[field]),float(forward[tick][field]),'J2/J4 and their timing must match forward')
                self.assertTrue(any(abs(float(original[i][names[0]+'_q_target_rad'])-float(forward[i][names[0]+'_q_target_rad']))>.1 for i in range(5900)))
            before=out.read_bytes()
            result=subprocess.run([str(BINARY),'--hardware-trajectory',str(out)],capture_output=True,text=True)
            self.assertNotEqual(result.returncode,0);self.assertEqual(out.read_bytes(),before)
            print(f'Uploaded reference: {5900*16} angles compared, max error={maximum}; terminal hold appended',flush=True)
    def test_cycle_selection_and_current_hardware_ranges(self):
        values=dict(line.split('=',1) for line in (PROJECT/'runtime/R4_1/hardware.conf').read_text().splitlines() if line and not line.startswith('#'))
        lower=list(map(float,values['lower_deg'].split(',')));upper=list(map(float,values['upper_deg'].split(',')))
        with tempfile.TemporaryDirectory(prefix='r4_2-counts-',dir=BINARY.parent) as temporary:
            for cycles in (2,4):
                _,rows=self.export(Path(temporary)/f'{cycles}.csv',cycles)
                self.assertEqual(len(rows),100*(3+7*cycles)+1)
                names=[name for name in rows[0] if name.endswith('_q_cmd_rad')]
                for row in rows:
                    for j,name in enumerate(names):
                        q=math.degrees(float(row[name]));self.assertGreaterEqual(q,lower[j]);self.assertLessEqual(q,upper[j])
            result=subprocess.run([str(BINARY),'--cycles','1','--check-gait'],capture_output=True,text=True)
            self.assertNotEqual(result.returncode,0)

if __name__=='__main__':unittest.main()
