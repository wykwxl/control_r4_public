# 功能与用途：自动化回归：检查控制器的R4模型身份、版本登记和显式功能入口，用于板端或隔离测试环境中的功能验证。
"""Shared model identity and explicit, separate gait/executor entry points."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

R4=Path(__file__).resolve().parents[1]
PROJECT=R4.parents[1]
REGISTRY=json.loads((R4/'versions.json').read_text(encoding='utf-8'))

class R4ReleaseTest(unittest.TestCase):
    def test_shared_assets_match_both_archives(self):
        model=R4/REGISTRY['shared_model']['directory']
        for name,expected in REGISTRY['shared_model']['files'].items():
            self.assertEqual(hashlib.sha256((model/name).read_bytes()).hexdigest(),expected,name)
        for torque in (10,15,20):
            xml=ET.parse(model/f'climb_robot_r4_torque{torque}.xml').getroot()
            motors={node.get('name') for node in xml.findall('./actuator/motor')}
            self.assertEqual(len(motors),16)
            for leg in ('front_left','front_right','rear_left','rear_right'):
                for joint in range(1,5):self.assertIn(f'{leg}_j{joint}_drive',motors)
        self.assertFalse((R4/'R4_2/models').exists(),'R4_2 must use the shared model')

    def test_source_and_mathematical_configuration_identity(self):
        one=REGISTRY['versions']['R4_1']
        for path,key in [('src/main.cpp','integrated_source_sha256'),('config/v0_r4.hpp','config_sha256')]:
            self.assertEqual(hashlib.sha256((R4/'R4_1'/path).read_bytes()).hexdigest(),one[key])
        two=REGISTRY['versions']['R4_2'];self.assertEqual(two['status'],'available')
        for path,expected in two['integrated_files'].items():
            self.assertEqual(hashlib.sha256((R4/'R4_2'/path).read_bytes()).hexdigest(),expected,path)
        for path,expected in two['unchanged_upstream_files'].items():
            self.assertEqual(hashlib.sha256((R4/'R4_2'/path).read_bytes()).hexdigest(),expected,path)

    def route(self,*args):
        return subprocess.run(['bash',str(PROJECT/'sim.sh'),*args],cwd=PROJECT,capture_output=True,text=True,timeout=10)

    def test_both_explicit_release_help_routes(self):
        for version in ('R4_1','R4_2'):
            result=self.route(version,'help')
            self.assertEqual(result.returncode,0,result.stderr);self.assertIn(version,result.stdout)
            self.assertIn('simulation only',result.stdout)
            result=self.route(version,'hw','help')
            self.assertEqual(result.returncode,0,result.stderr);self.assertIn('sim.sh '+version+' hw',result.stdout)

    def test_unknown_release_never_falls_back(self):
        for version in ('R4_0','R4_3','R4_bad'):
            result=self.route(version,'view');self.assertEqual(result.returncode,2,result.stderr)
            self.assertNotIn('servo_service.py',result.stdout+result.stderr)

    def test_antifold_is_nested_and_has_an_independent_selector(self):
        profile=R4/'R4_2/R4_2-1'
        self.assertTrue((profile/'adapter.py').is_file())
        self.assertTrue((profile/'upstream/trajectory/api.py').is_file())
        result=self.route('R4_2-1','help')
        self.assertEqual(result.returncode,0,result.stderr);self.assertIn('R4_2-1 hw',result.stdout)
        with patch.dict(os.environ,{'IM6014_R4_VERSION':'R4_2-1'}):
            spec=importlib.util.spec_from_file_location('client_antifold',PROJECT/'controllers/r4/service.py')
            client=importlib.util.module_from_spec(spec);spec.loader.exec_module(client)
        self.assertEqual(client.CONFIG,PROJECT/'runtime/R4_1/hardware.conf')
        self.assertEqual(client.BINARY,PROJECT/'build/R4_1/r4ctl')

    def test_shared_entry_help_and_run_requires_gait(self):
        for args in (('R4','help'),('R4','hw','help')):
            result=self.route(*args)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertIn('bash sim.sh R4 hw',result.stdout)
            self.assertIn('R4_1 hw run',result.stdout);self.assertIn('R4_2 hw run',result.stdout)
        result=self.route('R4','hw','run')
        self.assertEqual(result.returncode,1,result.stderr)
        self.assertIn('R4_1 hw run',result.stderr);self.assertIn('R4_2 hw run',result.stderr)
        for action in ('view','gait','build','run','home','service-start'):
            result=self.route('R4',action)
            self.assertEqual(result.returncode,2,result.stderr)
            self.assertNotIn('Build files have been written',result.stdout)

    def test_motion_requires_explicit_hardware_route(self):
        for version in ('R4_1','R4_2'):
            for action in ('run','home','service-start','zero'):
                result=self.route(version,action)
                self.assertEqual(result.returncode,2,result.stderr)
                self.assertIn('simulation only',result.stderr)
                self.assertNotIn('Build files have been written',result.stdout)

    def test_shared_hardware_service_and_separate_reference_identity(self):
        clients=[]
        for version in ('R4','R4_1','R4_2'):
            with patch.dict(os.environ,{'IM6014_R4_VERSION':version}):
                spec=importlib.util.spec_from_file_location('client_'+version,PROJECT/'controllers/r4/service.py')
                client=importlib.util.module_from_spec(spec);spec.loader.exec_module(client)
            self.assertEqual(client.CONFIG,PROJECT/'runtime/R4_1/hardware.conf')
            self.assertEqual(client.BINARY,PROJECT/'build'/('R4_1' if version=='R4' else version)/'r4ctl')
            self.assertEqual(client.SELECTOR,version)
            clients.append(client)
        self.assertEqual(len({client.UNIT for client in clients}),1)
        self.assertEqual(len({client.SOCKET for client in clients}),1)
        for version in ('R4_1','R4_2'):
            path=PROJECT/'config_templates'/f'{version.lower()}_hardware.conf.example'
            config=dict(line.split('=',1) for line in path.read_text().splitlines() if line and not line.startswith('#'))
            self.assertEqual(config['version'],version)
            self.assertEqual(config['motor_ids'],'1,2,3,4,1,2,3,4,5,6,7,8,5,6,7,8')
            self.assertEqual(config['zero_valid'],'false')
            self.assertEqual(config['directions_valid'],'false')
            self.assertEqual(config['limits_valid'],'false')
            self.assertEqual(config['trajectory'],f'trajectories/{version}/gait.csv')

    def test_uploaded_planner_snapshot_is_unmodified(self):
        profile=R4/'R4_2/position_profile'
        for path,expected in json.loads((profile/'SHA256SUMS.json').read_text(encoding='utf-8')).items():
            self.assertEqual(hashlib.sha256((profile/path).read_bytes()).hexdigest(),expected,path)
        info=json.loads((profile/'configs/frozen_profile.json').read_text())
        self.assertEqual((info['j1_swing_deg'],info['alpha3'],info['period_s']),(40,.9,7))

    def test_backward_snapshot_and_default_reference_are_independent(self):
        profile=R4/'R4_2/backward_position_profile'
        for path,expected in json.loads((profile/'SHA256SUMS.json').read_text(encoding='utf-8')).items():
            self.assertEqual(hashlib.sha256((profile/path).read_bytes()).hexdigest(),expected,path)
        backward=REGISTRY['versions']['R4_2']['backward']
        self.assertEqual(backward['command'],'bash sim.sh R4_2 hw back')
        path=PROJECT/backward['default_trajectory']['path']
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),backward['default_trajectory']['sha256'])
        self.assertNotEqual(path.read_bytes(),(PROJECT/'trajectories/R4_2/gait.csv').read_bytes())
        meta=json.loads(Path(str(path)+'.manifest.json').read_text())
        self.assertEqual((meta['direction'],meta['cycles'],meta['rows']),('backward',8,5901))

    def test_backward_requires_explicit_R4_2_selector(self):
        for version in ('R4','R4_1'):
            result=self.route(version,'hw','back')
            self.assertEqual(result.returncode,1,result.stderr)
            self.assertIn('R4_2 hw back',result.stderr)
            self.assertNotIn('Build files have been written',result.stdout)

if __name__=='__main__':unittest.main()
