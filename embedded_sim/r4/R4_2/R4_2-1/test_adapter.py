# 功能与用途：自动化回归：检查控制器的R4_2-1抗内折参考适配和缓存身份，用于板端或隔离测试环境中的功能验证。
"""Offline adapter contracts; temporary files only. Not run during integration."""
import csv
import hashlib
import io
import json
from pathlib import Path
import shutil
import tempfile
import unittest
import adapter


class AdapterTest(unittest.TestCase):
    def stage(self):
        temp=tempfile.TemporaryDirectory();self.addCleanup(temp.cleanup);root=Path(temp.name)
        for rel in ('runtime/R4_1/hardware.conf','embedded_sim/r4/models/climb_robot_r4_torque20.xml'):
            target=root/rel;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(adapter.ROOT/rel,target)
        return root

    def decode(self,data):
        stream=io.StringIO(data.decode());identity=stream.readline().strip()
        reader=csv.DictReader(stream);self.assertEqual(reader.fieldnames,adapter.HEADER)
        return identity,list(reader)

    def test_original_positions_startup_and_steady_cycle_are_retained(self):
        root=self.stage();oracle=adapter.oracle()
        for cycles in (1,2,4,6,8,12):
            data,meta=adapter.payload(cycles,root);identity,rows=self.decode(data)
            self.assertIn('version=R4_2-1',identity);self.assertEqual(len(rows),301+800*cycles)
            self.assertEqual(meta['period_s'],8);self.assertFalse(meta['hardware_validated'])
            for tick,row in enumerate(rows):
                expected=oracle[tick] if tick<len(oracle) else oracle[1100+(tick-1100)%800]
                self.assertEqual([float(row[n+'_q_cmd_rad']) for n in adapter.NAMES],expected)
                phase,loads=adapter.stage(tick,300+800*cycles)
                self.assertEqual(row['phase'],phase)
                self.assertEqual([float(row[l+'_support']) for l in adapter.LEGS],loads)
            self.assertNotEqual(oracle[300],oracle[1100])
            self.assertEqual(rows[-1]['phase'],'ANTIFOLD_C_COMPLETE_HOLD')
            self.assertEqual([float(rows[-1][n+'_dq_cmd_rad_s']) for n in adapter.NAMES],[0.]*16)

    def test_cache_identity_and_tampering_do_not_silently_run(self):
        root=self.stage();config=root/'runtime/R4_1/hardware.conf';before=config.read_bytes()
        with self.assertRaisesRegex(RuntimeError,'prepare-gaits'):adapter.prepared(2,root=root)
        path=adapter.prepared(2,generate=True,root=root)
        self.assertEqual(adapter.prepared(2,root=root),path);self.assertEqual(config.read_bytes(),before)
        path.write_bytes(path.read_bytes()+b'changed')
        with self.assertRaisesRegex(RuntimeError,'prepare-gaits'):adapter.prepared(2,root=root)
        repaired=adapter.prepared(2,generate=True,root=root)
        self.assertEqual(repaired,path)
        self.assertTrue(list((path.parent/'cache_backups').iterdir()))
        config.write_bytes(before+b'\n# recalibrated\n')
        with self.assertRaisesRegex(RuntimeError,'prepare-gaits'):adapter.prepared(2,root=root)

    def test_no_discrete_lift_or_motor_parameter_substitution(self):
        for value in (0,13,True,1.5):
            with self.assertRaises(RuntimeError):adapter.cycles_value(value)
        phase,loads=adapter.stage(350,1100)
        self.assertEqual(phase,'ANTIFOLD_C_SWING_A');self.assertEqual(loads,[0,1,1,0])
        phase,loads=adapter.stage(700,1100)
        self.assertEqual(phase,'ANTIFOLD_C_PRELOAD_B');self.assertEqual(loads,[1,1,1,1])

    def test_disabled_configured_ranges_do_not_clip_source_positions(self):
        root=self.stage();config=root/'runtime/R4_1/hardware.conf'
        lines=config.read_text().splitlines()
        lines=[('lower_deg='+','.join(['-1']*16)) if line.startswith('lower_deg=') else
               ('upper_deg='+','.join(['1']*16)) if line.startswith('upper_deg=') else line
               for line in lines if not line.startswith('joint_angle_limits_enabled=')]
        config.write_text('\n'.join(lines)+'\n')
        data,meta=adapter.payload(1,root)
        self.assertFalse(meta['joint_angle_limits_enabled'])
        _,rows=self.decode(data)
        self.assertGreater(max(abs(float(row[adapter.NAMES[0]+'_q_cmd_rad'])) for row in rows),.02)
        config.write_text(config.read_text()+'joint_angle_limits_enabled=true\n')
        with self.assertRaisesRegex(RuntimeError,'角度范围'):adapter.payload(1,root)


if __name__=='__main__':unittest.main()
