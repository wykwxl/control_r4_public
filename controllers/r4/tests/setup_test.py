# 功能与用途：自动化回归：检查控制器的硬件配置、假设备和后台服务准备，用于板端或隔离测试环境中的功能验证。
"""Board setup contract; fake device names and PTYs, never real serial I/O."""
import contextlib
import importlib.util
import io
import json
import hashlib
import os
from pathlib import Path
import select
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import Mock,patch

PROJECT=Path(__file__).resolve().parents[3]
VERSION=os.environ.get('IM6014_R4_VERSION','R4_1')

class SetupTest(unittest.TestCase):
    def setUp(self):
        spec=importlib.util.spec_from_file_location('r4_setup_client',PROJECT/'controllers/r4/service.py')
        self.client=importlib.util.module_from_spec(spec);spec.loader.exec_module(self.client)
        self.temp=tempfile.TemporaryDirectory(prefix='r4-setup-');self.root=Path(self.temp.name)
        self.client.ROOT=self.root;self.client.CONFIG=self.root/'runtime/R4_1/hardware.conf'
        self.client.BINARY=self.root/'build'/VERSION/'r4ctl';self.client.SERIAL_BY_ID=self.root/'by-id'
        target=self.root/'config_templates';target.mkdir()
        (target/'r4_1_hardware.conf.example').write_text((PROJECT/'config_templates/r4_1_hardware.conf.example').read_text())
        self.client.status=Mock(side_effect=FileNotFoundError('no active controller'))
        self.devices=[os.openpty() for _ in range(4)]
        self.paths=[os.ttyname(slave) for master,slave in self.devices]
        self.client.initialize()
    def tearDown(self):
        for master,slave in self.devices:
            self.assertFalse(select.select([master],[],[],0)[0],'setup must never send a motor command')
            os.close(master);os.close(slave)
        self.temp.cleanup()
    def arguments(self,paths=None):
        return [item for index,path in enumerate(paths or self.paths,1) for item in (f'--ch{index}',path)]
    def write(self,**updates):
        values=self.client.entries();values.update(updates)
        self.client.CONFIG.write_text(''.join(k+'='+v+'\n' for k,v in values.items()))
    def test_confirmed_topology_is_fixed(self):
        self.assertEqual(self.client.LEGS,('front_left','front_right','rear_left','rear_right'))
        self.assertEqual(self.client.entries()['motor_ids'],'1,2,3,4,1,2,3,4,5,6,7,8,5,6,7,8')
    def test_initialize_never_overwrites_existing_configuration(self):
        self.write(zero_rad='3,'*15+'3',zero_valid='true')
        prior=self.client.CONFIG.read_bytes();self.client.initialize()
        self.assertEqual(self.client.CONFIG.read_bytes(),prior)
    def test_list_is_read_only_and_missing_adapter_is_allowed(self):
        prior=self.client.CONFIG.read_bytes()
        with contextlib.redirect_stdout(io.StringIO()) as output:self.assertEqual(self.client.port_inventory(),[])
        self.assertIn('尚无',output.getvalue());self.assertEqual(self.client.CONFIG.read_bytes(),prior)
    def test_bind_four_independent_ports_without_motor_calibration(self):
        self.client.bind_ports(self.arguments());values=self.client.entries()
        self.assertEqual([values['port_'+leg] for leg in self.client.LEGS],self.paths)
        self.assertEqual(values['zero_valid'],'false');self.assertEqual(values['directions_valid'],'false')
        self.assertEqual(values['motor_ids'],'1,2,3,4,1,2,3,4,5,6,7,8,5,6,7,8')
    def test_duplicate_alias_or_missing_or_regular_file_cannot_bind(self):
        alias=self.root/'alias';alias.symlink_to(self.paths[0]);regular=self.root/'file';regular.write_text('not serial')
        prior=self.client.CONFIG.read_bytes()
        for second in (str(alias),str(self.root/'missing'),str(regular)):
            paths=self.paths.copy();paths[1]=second
            with self.assertRaises((RuntimeError,OSError)):self.client.bind_ports(self.arguments(paths))
            self.assertEqual(self.client.CONFIG.read_bytes(),prior)
    def test_same_physical_devices_keep_existing_calibration(self):
        self.client.bind_ports(self.arguments());self.write(directions_valid='true',zero_valid='true')
        aliases=[]
        for index,path in enumerate(self.paths):
            alias=self.root/f'port-{index}';alias.symlink_to(path);aliases.append(str(alias))
        self.client.bind_ports(self.arguments(aliases))
        self.assertEqual(self.client.entries()['zero_valid'],'true');self.assertEqual(self.client.entries()['directions_valid'],'true')
    def test_rewire_preserves_numbers_but_marks_calibration_for_review(self):
        self.client.bind_ports(self.arguments());self.write(zero_valid='true',directions_valid='true',limits_valid='true',zero_rad=','.join(['2']*16))
        reordered=self.paths.copy();reordered[0],reordered[1]=reordered[1],reordered[0]
        self.client.bind_ports(self.arguments(reordered));values=self.client.entries()
        self.assertEqual(values['zero_rad'],','.join(['2']*16));self.assertEqual(values['zero_valid'],'false')
        self.assertEqual(values['directions_valid'],'false');self.assertEqual(values['limits_valid'],'true')
    def test_active_controller_configuration_cannot_be_rebound(self):
        self.client.status=Mock(return_value={'state':'WAIT'})
        prior=self.client.CONFIG.read_bytes()
        with self.assertRaisesRegex(RuntimeError,'运行中'):self.client.bind_ports(self.arguments())
        self.assertEqual(self.client.CONFIG.read_bytes(),prior)
    def test_deploy_builds_and_previews_without_starting_motors_or_service(self):
        self.client.BINARY.parent.mkdir(parents=True);self.client.BINARY.write_bytes(b'fake compiler output')
        prior=self.client.CONFIG.read_bytes()
        with patch.object(self.client,'build') as build,patch.object(self.client,'prepare_gaits',return_value=[]) as prepare,\
             patch.object(self.client.subprocess,'run') as execute:
            self.client.deploy();build.assert_called_once()
            prepare.assert_called_once_with()
            self.assertEqual(execute.call_count,1)
            self.assertEqual(execute.call_args.args[0],[str(self.client.BINARY),'preview','--config',str(self.client.CONFIG),'--gait',VERSION])
        data=json.loads((self.client.CONFIG.parent/'deployment.json').read_text())
        self.assertFalse(data['ports_configured']);self.assertFalse(data['calibrated']);self.assertFalse(data['motor_commands_sent'])
        self.assertEqual(self.client.CONFIG.read_bytes(),prior)

    def test_port_inventory_uses_configured_bus_ids(self):
        # Per-port lists must come from the config, not the old alternating-ID rule.
        with contextlib.redirect_stdout(io.StringIO()) as output:self.client.port_inventory()
        lines=output.getvalue().splitlines()
        self.assertIn('CH1 front_left J1..J4 ID1,2,3,4:',lines[0])
        self.assertIn('CH2 front_right J5..J8 ID1,2,3,4:',lines[1])
        self.assertIn('CH3 rear_left J9..J12 ID5,6,7,8:',lines[2])
        self.assertIn('CH4 rear_right J13..J16 ID5,6,7,8:',lines[3])
    def test_update_ids_preserves_ports_numbers_gains_and_backup(self):
        self.client.bind_ports(self.arguments())
        self.write(motor_ids='1,2,3,4,5,6,7,8,1,2,3,4,5,6,7,8',
                   zero_rad=','.join(['2']*16),zero_valid='true',directions_valid='true',limits_valid='true')
        prior=self.client.CONFIG.read_bytes();old=self.client.entries()
        self.client.update_motor_ids();values=self.client.entries()
        self.assertEqual(values['motor_ids'],'1,2,3,4,1,2,3,4,5,6,7,8,5,6,7,8')
        self.assertEqual(values['zero_valid'],'false');self.assertEqual(values['directions_valid'],'false')
        for key in old:
            if key not in ('motor_ids','zero_valid','directions_valid'):self.assertEqual(values[key],old[key],key)
        backups=list(self.client.CONFIG.parent.glob('hardware.conf.before_motor_ids_*'))
        self.assertEqual(len(backups),1);self.assertEqual(backups[0].read_bytes(),prior)
    def test_update_ids_is_idempotent_and_keeps_confirmed_calibration(self):
        self.write(zero_valid='true',directions_valid='true')
        prior=self.client.CONFIG.read_bytes();self.client.update_motor_ids()
        self.assertEqual(self.client.CONFIG.read_bytes(),prior)
        self.assertFalse(list(self.client.CONFIG.parent.glob('hardware.conf.before_motor_ids_*')))
    def test_active_controller_id_map_cannot_be_changed(self):
        self.write(motor_ids='1,2,3,4,5,6,7,8,1,2,3,4,5,6,7,8')
        self.client.status=Mock(return_value={'state':'WAIT'})
        prior=self.client.CONFIG.read_bytes()
        with self.assertRaisesRegex(RuntimeError,'运行中'):self.client.update_motor_ids()
        self.assertEqual(self.client.CONFIG.read_bytes(),prior)
    def test_hardware_test_dispatches_selected_release(self):
        self.client.BINARY.parent.mkdir(parents=True);self.client.BINARY.write_text('prebuilt');self.client.BINARY.chmod(0o755)
        with patch.object(self.client.sys,'argv',['service.py','test']),patch.object(self.client,'initialize'),\
             patch.object(self.client,'build') as build,patch.object(self.client.subprocess,'call',return_value=0) as execute:
            self.assertEqual(self.client.main(),0);build.assert_not_called()
            self.assertEqual(execute.call_args.args[0],['ctest','--test-dir',str(self.root/'build'/VERSION),
                                                      '--output-on-failure','-R',f'^{VERSION.lower()}_hardware_'])

    def test_selected_gait_routes_to_same_backend_without_changing_hardware_config(self):
        before=self.client.CONFIG.read_bytes();path=self.root/'selected.csv'
        self.client.status=Mock(return_value={'version':'R4_2' if VERSION=='R4_1' else 'R4_1',
            'ready':True,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True,'default_trajectories':{VERSION:str(path)}})
        with patch.object(self.client.sys,'argv',['service.py','run','--no-watch']),\
             patch.object(self.client,'call',return_value='OK loading') as send,patch.object(self.client,'build') as build:
            self.assertEqual(self.client.main(),0)
            send.assert_called_once_with(f'run-gait {VERSION} 0 {path}');build.assert_not_called()
        self.assertEqual(self.client.CONFIG.read_bytes(),before)

    def test_shared_steps_request_and_frozen_cycle_choices(self):
        count=4;path=self.root/'chosen.csv';before=self.client.CONFIG.read_bytes()
        self.client.status=Mock(return_value={'version':'R4_1','ready':True,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True})
        option='--steps' if VERSION=='R4_1' else '--cycles'
        with patch.object(self.client.sys,'argv',['service.py','run',option,str(count),'--no-watch']),\
             patch.object(self.client,'prepare_steps',return_value=path) as prepare,\
             patch.object(self.client,'call',return_value='OK queued') as send:
            self.assertEqual(self.client.main(),0);prepare.assert_called_once_with(count)
            send.assert_called_once_with(f'run-gait {VERSION} {count} {path}')
        self.assertEqual(self.client.CONFIG.read_bytes(),before)
        if VERSION=='R4_2':
            with patch.object(self.client.sys,'argv',['service.py','run','--cycles','1']):
                with self.assertRaisesRegex(RuntimeError,'2/4/8'):self.client.main()

    def test_common_run_requires_explicit_gait_before_any_side_effect(self):
        with patch.object(self.client,'SELECTOR','R4'),patch.object(self.client,'initialize') as initialize,\
             patch.object(self.client,'build') as build,patch.object(self.client,'call') as send,\
             patch.object(self.client,'prepare_steps') as prepare:
            for options in ([],['--steps','4'],['--cycles','2']):
                with self.subTest(options=options),patch.object(self.client.sys,'argv',['service.py','run',*options]):
                    with self.assertRaisesRegex(RuntimeError,'R4_1 hw run.*R4_2 hw run'):self.client.main()
            initialize.assert_not_called();build.assert_not_called();send.assert_not_called();prepare.assert_not_called()
            self.client.status.assert_not_called()

    def test_common_support_commands_reuse_active_other_gait_without_build(self):
        before=self.client.CONFIG.read_bytes()
        self.client.status=Mock(return_value={'version':'R4_2','state':'MOTION_HOLD','log':'same-session.csv'})
        with patch.object(self.client,'SELECTOR','R4'),patch.object(self.client,'initialize') as initialize,\
             patch.object(self.client,'build') as build,patch.object(self.client,'show'),\
             patch.object(self.client,'watch',return_value=0) as watch,\
             patch.object(self.client,'call',return_value='OK') as send:
            for action in ('home','hold','stop','start','status','watch'):
                send.reset_mock();watch.reset_mock()
                with self.subTest(action=action),patch.object(self.client.sys,'argv',['service.py',action,'--no-watch']):
                    self.assertEqual(self.client.main(),0)
                    if action in ('home','hold','stop'):send.assert_called_once_with(action)
                    else:send.assert_not_called()
                    if action=='watch':watch.assert_called_once_with()
            initialize.assert_not_called();build.assert_not_called()
        self.assertEqual(self.client.CONFIG.read_bytes(),before)

    @unittest.skipUnless(VERSION=='R4_1','R4_1 step-count client')
    def test_run_steps_and_alias_are_per_request_and_preserve_configuration(self):
        for option in ('--steps','--step'):
            self.client.status=Mock(return_value={'state':'WAIT','ready':True,'run_steps_supported':True})
            before=self.client.CONFIG.read_bytes();path=self.root/'steps_7.csv'
            with patch.object(self.client.sys,'argv',['service.py','run',option,'7','--no-watch']),\
                 patch.object(self.client,'prepare_steps',return_value=path) as prepare,\
                 patch.object(self.client,'call',return_value='OK queued') as send:
                self.assertEqual(self.client.main(),0)
                prepare.assert_called_once_with(7);send.assert_called_once_with(f'run-file 7 {path}')
            self.assertEqual(self.client.CONFIG.read_bytes(),before)
    @unittest.skipUnless(VERSION=='R4_1','R4_1 step-count client')
    def test_steps_require_run_positive_integer_and_new_resident_controller(self):
        self.assertEqual(self.client.positive_steps('20'),20)
        for invalid in ('0','-1','1.5','words'):
            with self.assertRaises((ValueError,self.client.argparse.ArgumentTypeError)):self.client.positive_steps(invalid)
        self.client.status=Mock(return_value={'ready':True})
        with patch.object(self.client.sys,'argv',['service.py','run','--steps','20']),\
             patch.object(self.client,'prepare_steps') as prepare:
            with self.assertRaisesRegex(RuntimeError,'停启服务'):self.client.main()
            prepare.assert_not_called()
        with patch.object(self.client.sys,'argv',['service.py','home','--steps','20']):
            with self.assertRaisesRegex(RuntimeError,'只用于run'):self.client.main()

    def prepare_launcher(self):
        shutil.copyfile(PROJECT/'sim.sh',self.root/'sim.sh')
        (self.root/'scripts').mkdir()
        shutil.copyfile(PROJECT/'scripts/version_common.sh',self.root/'scripts/version_common.sh')
        (self.root/'embedded_sim/r4').mkdir(parents=True)
        (self.root/'embedded_sim/r4/CMakeLists.txt').write_text('# fake source for launcher test\n')
        tools=self.root/'bin';tools.mkdir()
        compiler=tools/'cmake'
        compiler.write_text('#!/bin/sh\nprintf "%s\\n" "$*" >> "$R4_TEST_CMAKE_CALLS"\n')
        compiler.chmod(0o755)
        return dict(os.environ,PATH=str(tools)+os.pathsep+os.environ['PATH'],
                    R4_TEST_CMAKE_CALLS=str(self.root/'cmake_calls.txt'))

    def test_common_launcher_preserves_all_shared_action_arguments(self):
        env=self.prepare_launcher();client=self.root/'controllers/r4';client.mkdir(parents=True)
        (client/'service.py').write_text('import json,os,sys\nprint(json.dumps([os.environ["IM6014_R4_VERSION"],sys.argv[1:]]))\n')
        actions=('deploy','ports','bind','update-ids','build','test','preview','validate','latency','check','zero',
                 'start','home','hold','status','watch','stop','prepare','service-install','service-start',
                 'service-stop','service-disable','logs','prepare-gaits')
        for action in actions:
            with self.subTest(action=action):
                args=[action,'--ch1','/fake/one'] if action=='bind' else [action]
                result=subprocess.run(['bash',str(self.root/'sim.sh'),'R4','hw',*args],env=env,
                                      capture_output=True,text=True,timeout=5)
                self.assertEqual(result.returncode,0,result.stderr)
                self.assertEqual(json.loads(result.stdout),['R4',args])
        self.assertFalse((self.root/'cmake_calls.txt').exists())

    def test_service_start_checks_backend_then_starts_without_compiling(self):
        with patch.object(self.client.os,'geteuid',return_value=0),patch.object(self.client,'build') as build,\
             patch.object(self.client,'prepare_gaits') as prepare,patch.object(self.client.sys.stdout,'isatty',return_value=False),\
             patch.object(self.client,'require_support_binary') as capability,\
             patch.object(self.client.subprocess,'run') as execute:
            self.assertEqual(self.client.service('service-start'),0)
            capability.assert_called_once_with(self.root/'build/R4_1/r4ctl')
            execute.assert_called_once_with(['systemctl','start','--no-block','im6014-r4-servo.service'],check=True)
            build.assert_not_called();prepare.assert_not_called()

    def test_service_install_missing_binary_reports_deploy_without_compiling(self):
        with patch.object(self.client.os,'geteuid',return_value=0),patch.object(self.client,'build') as build,\
             patch.object(self.client.subprocess,'run') as execute:
            with self.assertRaisesRegex(RuntimeError,'不会自动编译.*hw deploy'):self.client.service('service-install')
            build.assert_not_called();execute.assert_not_called()

    def test_old_backend_cannot_silently_accept_optimized_run(self):
        self.client.status=Mock(return_value={'ready':True,'shared_r4_backend':True,'support_control_revision':0})
        with patch.object(self.client.sys,'argv',['service.py','run','--no-watch']),\
             patch.object(self.client,'call') as send,patch.object(self.client,'build') as build:
            with self.assertRaisesRegex(RuntimeError,'旧版'):self.client.main()
            send.assert_not_called();build.assert_not_called()

    def test_capability_probe_of_old_binary_never_builds_or_starts_service(self):
        with patch.object(self.client,'require_binary'),patch.object(self.client,'build') as build,\
             patch.object(self.client.subprocess,'run',return_value=subprocess.CompletedProcess([],1,'','old version')) as execute:
            with self.assertRaisesRegex(RuntimeError,'尚未包含版本8'):
                self.client.require_support_binary(self.client.BINARY)
            self.assertEqual(execute.call_args.args[0],[str(self.client.BINARY),'capabilities'])
            build.assert_not_called()

    def test_native_runtime_uses_prebuilt_binary_without_build_or_export(self):
        self.client.BINARY.parent.mkdir(parents=True);self.client.BINARY.write_text('prebuilt');self.client.BINARY.chmod(0o755)
        for action in ('home','hold','run','stop','preview','validate','check','zero'):
            with self.subTest(action=action),patch.object(self.client.sys,'argv',['service.py',action]),\
                 patch.object(self.client,'build') as build,patch.object(self.client,'prepare_gaits') as prepare,\
                 patch.object(self.client,'require_support_binary'),\
                 patch.object(self.client.os,'execv') as execute:
                self.client.main();build.assert_not_called();prepare.assert_not_called()
                command=execute.call_args.args[1]
                self.assertEqual(command[:2],[str(self.client.BINARY),action])
                self.assertEqual(command[2:6],['--config',str(self.client.CONFIG),'--gait',VERSION])

    def test_missing_runtime_binary_never_triggers_compilation(self):
        for action in ('home','hold','run','stop','preview','validate','check','zero','test'):
            with self.subTest(action=action),patch.object(self.client.sys,'argv',['service.py',action]),\
                 patch.object(self.client,'build') as build,patch.object(self.client.subprocess,'run') as execute:
                with self.assertRaisesRegex(RuntimeError,'不会自动编译.*hw deploy'):self.client.main()
                build.assert_not_called();execute.assert_not_called()

    def test_explicit_shared_build_compiles_both_releases(self):
        with patch.object(self.client,'SELECTOR','R4'),patch.object(self.client.subprocess,'run') as execute:
            self.client.build()
            self.assertEqual([call.args[0] for call in execute.call_args_list],
                             [['bash',str(self.root/'sim.sh'),version,'build'] for version in ('R4_1','R4_2')])

    def test_common_deploy_builds_both_and_records_prepared_paths_without_starting_service(self):
        before=self.client.CONFIG.read_bytes();self.client.BINARY.parent.mkdir(parents=True)
        self.client.BINARY.write_text('prebuilt');paths=[self.root/f'plan-{i}.csv' for i in range(5)]
        with patch.object(self.client,'SELECTOR','R4'),patch.object(self.client,'prepare_gaits',return_value=paths),\
             patch.object(self.client.subprocess,'run') as execute:
            self.client.deploy()
            self.assertEqual([call.args[0] for call in execute.call_args_list],
                [['bash',str(self.root/'sim.sh'),version,'build'] for version in ('R4_1','R4_2')]+
                [[str(self.client.BINARY),'preview','--config',str(self.client.CONFIG),'--gait',VERSION]])
        report=json.loads((self.client.CONFIG.parent/'deployment.json').read_text())
        self.assertEqual(report['build_versions'],['R4_1','R4_2'])
        self.assertEqual(report['prepared_trajectories'],list(map(str,paths)))
        self.assertFalse(report['service_started']);self.assertFalse(report['motor_commands_sent'])
        self.assertEqual(self.client.CONFIG.read_bytes(),before)

    def test_run_missing_plan_keeps_backend_and_config_without_export(self):
        before=self.client.CONFIG.read_bytes()
        self.client.status=Mock(return_value={'ready':True,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True})
        with patch.object(self.client.sys,'argv',['service.py','run','--steps','4','--no-watch']),\
             patch.object(self.client,'step_plan_key',return_value='test-key'),\
             patch.object(self.client,'build') as build,patch.object(self.client,'call') as send,\
             patch.object(self.client.subprocess,'run') as execute:
            with self.assertRaisesRegex(RuntimeError,'未发送运动请求.*prepare-gaits'):self.client.main()
            build.assert_not_called();send.assert_not_called();execute.assert_not_called()
        self.assertEqual(self.client.CONFIG.read_bytes(),before)
        self.assertFalse((self.root/'runtime'/VERSION/'trajectories').exists())

    def test_explicit_preparation_generates_then_run_only_reads_cache(self):
        exporter=self.root/'build'/VERSION/('r4_1_sim' if VERSION=='R4_1' else 'r4_2_export')
        exporter.parent.mkdir(parents=True);exporter.write_text('prebuilt');exporter.chmod(0o755)
        identity=f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256=fake\n'
        rows='t_s,phase,swing_leg\n'
        if VERSION=='R4_1':rows+=''.join(f'{i},lift,0\n{i+.5},touchdown,0\n' for i in range(4))+'4,done,-1\n'
        else:rows+='31,COMPLETE_HOLD,-1\n'
        def export(command,**kwargs):
            self.assertEqual(command[0],str(exporter))
            Path(command[command.index('--hardware-trajectory')+1]).write_text(identity+rows)
        with patch.object(self.client,'step_plan_key',return_value='test-key'),patch.object(self.client,'build') as build,\
             patch.object(self.client.subprocess,'run',side_effect=export) as execute:
            path=self.client.prepare_steps(4,generate=True)
            execute.assert_called_once();execute.reset_mock()
            self.assertEqual(self.client.prepare_steps(4),path)
            execute.assert_not_called();build.assert_not_called()
            path.write_text('invalid cache')
            with self.assertRaisesRegex(RuntimeError,'缓存无效'):self.client.prepare_steps(4)
            execute.assert_not_called()

    def test_prepare_missing_exporter_does_not_build(self):
        with patch.object(self.client,'step_plan_key',return_value='test-key'),patch.object(self.client,'build') as build,\
             patch.object(self.client.subprocess,'run') as execute:
            with self.assertRaisesRegex(RuntimeError,'不会自动编译.*hw deploy'):self.client.prepare_steps(4,generate=True)
            build.assert_not_called();execute.assert_not_called()

    def test_common_preparation_covers_both_gaits_and_custom_count_requires_selector(self):
        with patch.object(self.client,'SELECTOR','R4'),patch.object(self.client,'prepare_steps',return_value=self.root/'plan.csv') as prepare:
            self.client.prepare_gaits()
            self.assertEqual([(call.args[0],call.kwargs) for call in prepare.call_args_list],
                [(count,{'generate':True,'version':version}) for version,counts in
                 (('R4_1',(4,8)),('R4_2',(2,4,8))) for count in counts]+
                [(count,{'generate':True,'version':'R4_2','direction':'backward'}) for count in (2,4,8)]+
                [(count,{'generate':True,'version':'R4_2','direction':direction}) for direction in ('left','right') for count in (1,2,4,8)])
            with patch.object(self.client.sys,'argv',['service.py','prepare-gaits','--steps','12']):
                with self.assertRaisesRegex(RuntimeError,'请选择R4_1或R4_2'):self.client.main()

    def test_antifold_run_is_separate_and_requires_new_backend(self):
        self.client.status=Mock(return_value={'ready':True,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True,'antifold_c_supported':True})
        with patch.object(self.client,'SELECTOR','R4_2-1'),patch.object(self.client,'VERSION','R4_2-1'),\
             patch.object(self.client,'prepare_steps',return_value=self.root/'antifold.csv') as prepare,\
             patch.object(self.client,'call',return_value='OK') as send,patch.object(self.client,'build') as build:
            for count in (1,2,4,6,8,12):
                prepare.reset_mock();send.reset_mock()
                with patch.object(self.client.sys,'argv',['service.py','run','--cycles',str(count),'--no-watch']):self.client.main()
                prepare.assert_called_once_with(count)
                send.assert_called_once_with(f'run-gait R4_2-1 {count} {self.root/"antifold.csv"}')
            build.assert_not_called();prepare.reset_mock();send.reset_mock()
            self.client.status.return_value['antifold_c_supported']=False
            with patch.object(self.client.sys,'argv',['service.py','run','--no-watch']):
                with self.assertRaisesRegex(RuntimeError,'尚不支持R4_2-1'):self.client.main()
            prepare.assert_not_called();send.assert_not_called()

    def test_antifold_preparation_never_calls_original_exporter(self):
        adapter=Mock();adapter.prepared.return_value=self.root/'antifold.csv'
        with patch.object(self.client,'antifold_adapter',return_value=adapter),patch.object(self.client.subprocess,'run') as execute:
            path=self.client.prepare_steps(6,version='R4_2-1',generate=True)
            self.assertEqual(path,self.root/'antifold.csv')
            adapter.prepared.assert_called_once_with(6,generate=True,root=self.root);execute.assert_not_called()

    def backward_fixture(self,cycles=8):
        model=self.root/'embedded_sim/r4/models/climb_robot_r4_torque20.xml';model.parent.mkdir(parents=True,exist_ok=True)
        model.write_text('fake XML for client identity test')
        path=self.root/'trajectories/R4_2/backward.csv';path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(f'# im6014_r4_trajectory version=R4_2 schema=1 rate_hz=100 model_sha256=fake\nt_s,phase,swing_leg\n{3+7*cycles},COMPLETE_HOLD,-1\n')
        meta=dict(version='R4_2',profile=self.client.BACKWARD_PROFILE,direction='backward',cycles=cycles,
                  csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),model_sha256=hashlib.sha256(model.read_bytes()).hexdigest())
        Path(str(path)+'.manifest.json').write_text(json.dumps(meta))
        return path

    def test_backward_selector_and_options_are_explicit_before_any_motor_request(self):
        with patch.object(self.client,'build') as build,patch.object(self.client,'call') as send:
            for selector in ('R4','R4_1'):
                with self.subTest(selector=selector),patch.object(self.client,'SELECTOR',selector),\
                     patch.object(self.client.sys,'argv',['service.py','back']):
                    with self.assertRaisesRegex(RuntimeError,'R4_2 hw back'):self.client.main()
            with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client,'VERSION','R4_2'):
                for args in (['back','--trajectory','forward.csv'],['run','--backward'],['back','--cycles','1']):
                    with self.subTest(args=args),patch.object(self.client.sys,'argv',['service.py',*args]):
                        with self.assertRaises(RuntimeError):self.client.main()
            send.assert_not_called();build.assert_not_called();self.client.status.assert_not_called()

    def test_default_backward_and_forward_are_separate_requests_same_configuration(self):
        before=self.client.CONFIG.read_bytes();backward=self.backward_fixture();forward=self.root/'forward.csv'
        self.client.status=Mock(return_value={'ready':True,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True,'default_trajectories':{'R4_2':str(forward)}})
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client,'VERSION','R4_2'),\
             patch.object(self.client,'call',return_value='OK') as send,patch.object(self.client,'build') as build,\
             patch.object(self.client.subprocess,'run') as execute:
            for action,path in (('back',backward),('run',forward),('back',backward)):
                send.reset_mock()
                with patch.object(self.client.sys,'argv',['service.py',action,'--no-watch']):self.client.main()
                send.assert_called_once_with(f'run-gait R4_2 0 {path}')
            build.assert_not_called();execute.assert_not_called()
        self.assertEqual(self.client.CONFIG.read_bytes(),before)

    def test_backward_count_uses_only_backward_cache_and_busy_backend_is_untouched(self):
        self.client.status=Mock(return_value={'ready':True,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True})
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client,'VERSION','R4_2'),\
             patch.object(self.client.sys,'argv',['service.py','back','--cycles','2','--no-watch']),\
             patch.object(self.client,'prepare_steps',return_value=self.root/'backward_2.csv') as prepare,\
             patch.object(self.client,'call',return_value='OK') as send:
            self.client.main();prepare.assert_called_once_with(2,direction='backward')
            send.assert_called_once_with(f'run-gait R4_2 2 {self.root/"backward_2.csv"}')
            prepare.reset_mock();send.reset_mock();self.client.status.return_value['ready']=False
            with self.assertRaisesRegex(RuntimeError,'正在运动'):self.client.main()
            prepare.assert_not_called();send.assert_not_called()

    def test_forward_substitution_or_tampered_backward_csv_is_rejected_while_holding(self):
        path=self.backward_fixture();meta_path=Path(str(path)+'.manifest.json');original=meta_path.read_text()
        self.client.status=Mock(return_value={'ready':True,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True})
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client,'VERSION','R4_2'),\
             patch.object(self.client.sys,'argv',['service.py','back','--no-watch']),patch.object(self.client,'call') as send:
            meta=json.loads(original);meta['profile']='J140_A090_J4_HOME_HOLD';meta_path.write_text(json.dumps(meta))
            with self.assertRaisesRegex(RuntimeError,'身份清单无效'):self.client.main()
            meta_path.write_text(original);path.write_text(path.read_text()+'modified\n')
            with self.assertRaisesRegex(RuntimeError,'身份清单无效'):self.client.main()
            send.assert_not_called()

    def test_backward_only_preparation_is_explicit_and_does_not_touch_forward(self):
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client,'VERSION','R4_2'),\
             patch.object(self.client.sys,'argv',['service.py','prepare-gaits','--backward','--cycles','2']),\
             patch.object(self.client,'prepare_steps',return_value=self.root/'backward_2.csv') as prepare:
            self.client.main();prepare.assert_called_once_with(2,generate=True,version='R4_2',direction='backward')

    def test_joint_release_commands_dispatch_without_motor_io(self):
        before=self.client.CONFIG.read_bytes()
        with patch.object(self.client,'SELECTOR','R4'),patch.object(self.client.os,'execv') as execute,\
             patch.object(self.client,'build') as build,patch.object(self.client,'call') as send:
            for arguments in (['release','J1'],['release','J2','J4'],['lock','j16'],['lock','all']):
                execute.reset_mock()
                with patch.object(self.client.sys,'argv',['service.py',*arguments]):self.assertEqual(self.client.main(),0)
                execute.assert_called_once_with(self.client.sys.executable,[self.client.sys.executable,
                    str(self.root/'diagnostics/r4_joint_diagnostic.py'),*arguments])
            build.assert_not_called();send.assert_not_called();self.client.status.assert_not_called()
        self.assertEqual(self.client.CONFIG.read_bytes(),before)

    def test_joint_release_requires_common_r4_selector(self):
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client.os,'execv') as execute,\
             patch.object(self.client.sys,'argv',['service.py','release','J1']):
            with self.assertRaisesRegex(RuntimeError,'公共入口'):self.client.main()
            execute.assert_not_called()

    def test_old_angle_command_is_retired_without_dispatch(self):
        with patch.object(self.client,'SELECTOR','R4'),patch.object(self.client.os,'execv') as execute,\
             patch.object(self.client,'call') as send,patch.object(self.client.sys,'argv',['service.py','J1','-60']):
            with self.assertRaisesRegex(RuntimeError,'已停用'):self.client.main()
            execute.assert_not_called();send.assert_not_called()

    def test_short_stationary_diagnostic_preserves_gait_and_selected_legs(self):
        before=self.client.CONFIG.read_bytes()
        with patch.object(self.client.os,'execv') as execute,patch.object(self.client,'build') as build,\
             patch.object(self.client,'call') as send:
            for selector in ('R4_1','R4_2'):
                for legs in (['fl'],['FL','RR'],['FR','RL']):
                    with self.subTest(selector=selector,legs=legs),patch.object(self.client,'SELECTOR',selector),\
                         patch.object(self.client.sys,'argv',['service.py','diag',*legs,'--no-watch']):
                        execute.reset_mock();self.assertEqual(self.client.main(),0)
                        execute.assert_called_once_with(self.client.sys.executable,[self.client.sys.executable,
                            str(self.root/'diagnostics/r4_stationary_diagnostic.py'),'run','--gait',selector,
                            '--legs',*[leg.upper() for leg in legs],'--no-watch'])
            send.assert_not_called();build.assert_not_called();self.client.status.assert_not_called()
        self.assertEqual(self.client.CONFIG.read_bytes(),before)

    def test_short_diagnostic_rejects_duplicate_or_three_legs_before_dispatch(self):
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client.os,'execv') as execute:
            for legs in (['FL','FL'],['FL','FR','RL']):
                with self.subTest(legs=legs),patch.object(self.client.sys,'argv',['service.py','diag',*legs]):
                    with self.assertRaisesRegex(RuntimeError,'不同的腿'):self.client.main()
            execute.assert_not_called()

    def test_common_full_diagnostic_command_stays_compatible(self):
        arguments=['run','--gait','R4_1','--legs','FL','RR']
        with patch.object(self.client,'SELECTOR','R4'),patch.object(self.client.os,'execv') as execute,\
             patch.object(self.client.sys,'argv',['service.py','diag',*arguments]):
            self.assertEqual(self.client.main(),0)
            execute.assert_called_once_with(self.client.sys.executable,[self.client.sys.executable,
                str(self.root/'diagnostics/r4_stationary_diagnostic.py'),*arguments])

    def test_wsad_aliases_select_four_separate_files_without_build_or_export(self):
        self.client.status=Mock(return_value={'ready':True,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True})
        before=self.client.CONFIG.read_bytes()
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client,'VERSION','R4_2'),\
             patch.object(self.client,'prepare_steps') as prepare,patch.object(self.client,'call',return_value='OK') as send,\
             patch.object(self.client,'build') as build,patch.object(self.client.subprocess,'run') as execute:
            for alias,direction in (('W','forward'),('S','backward'),('A','left'),('D','right')):
                prepare.reset_mock();send.reset_mock();path=self.root/(direction+'.csv');prepare.return_value=path
                with patch.object(self.client.sys,'argv',['service.py',alias,'--cycles','2','--no-watch']):self.client.main()
                if direction=='forward':prepare.assert_called_once_with(2)
                else:prepare.assert_called_once_with(2,direction=direction)
                send.assert_called_once_with(f'run-gait R4_2 2 {path}')
            build.assert_not_called();execute.assert_not_called()
        self.assertEqual(self.client.CONFIG.read_bytes(),before)

    def test_busy_turn_request_does_not_replace_current_motion(self):
        self.client.status=Mock(return_value={'ready':False,'shared_r4_backend':True,'support_control_revision':8,'runtime_fault_hold_supported':True})
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client,'VERSION','R4_2'),\
             patch.object(self.client.sys,'argv',['service.py','left','--no-watch']),\
             patch.object(self.client,'prepare_steps') as prepare,patch.object(self.client,'call') as send:
            with self.assertRaisesRegex(RuntimeError,'正在运动'):self.client.main()
            prepare.assert_not_called();send.assert_not_called()

    def test_missing_turn_cache_only_reports_preparation_command(self):
        with patch.object(self.client,'step_plan_key',return_value='new-turn'),\
             patch.object(self.client,'build') as build,patch.object(self.client.subprocess,'run') as execute:
            with self.assertRaisesRegex(RuntimeError,'prepare-gaits --direction left --cycles 1'):
                self.client.prepare_steps(1,version='R4_2',direction='left')
            build.assert_not_called();execute.assert_not_called()

    def test_foreground_backward_maps_to_existing_native_run_with_explicit_file(self):
        path=self.backward_fixture();self.client.BINARY.parent.mkdir(parents=True)
        self.client.BINARY.write_text('prebuilt');self.client.BINARY.chmod(0o755)
        with patch.object(self.client,'SELECTOR','R4_2'),patch.object(self.client,'VERSION','R4_2'),\
             patch.object(self.client.sys,'argv',['service.py','back']),patch.object(self.client.os,'execv') as execute,\
             patch.object(self.client,'build') as build:
            self.client.main()
            command=execute.call_args.args[1]
            self.assertEqual(command[:6],[str(self.client.BINARY),'run','--config',str(self.client.CONFIG),'--gait','R4_2'])
            self.assertEqual(command[6:10],['--trajectory',str(path),'--steps','8']);build.assert_not_called()
    def test_uploaded_foreign_cache_is_archived_and_build_continues(self):
        env=self.prepare_launcher();build=self.root/'build'/VERSION;build.mkdir(parents=True)
        (build/'CMakeCache.txt').write_text('CMAKE_HOME_DIRECTORY:INTERNAL=/foreign/source\nCMAKE_CACHEFILE_DIR:INTERNAL=/foreign/build\n')
        (build/'sentinel').write_text('retain uploaded files')
        calibration=self.client.CONFIG.read_bytes()
        result=subprocess.run(['bash',str(self.root/'sim.sh'),VERSION,'build'],env=env,capture_output=True,text=True,timeout=5)
        self.assertEqual(result.returncode,0,result.stderr)
        archived=list((self.root/'build').glob(VERSION+'.uploaded_*'))
        self.assertEqual(len(archived),1)
        self.assertEqual((archived[0]/'sentinel').read_text(),'retain uploaded files')
        self.assertEqual(self.client.CONFIG.read_bytes(),calibration)
        self.assertEqual(len((self.root/'cmake_calls.txt').read_text().splitlines()),2)
        self.assertIn('正在本机重新编译',result.stdout)
    def test_matching_cache_is_kept_and_linked_foreign_cache_is_not_moved(self):
        env=self.prepare_launcher();build=self.root/'build'/VERSION;build.mkdir(parents=True)
        cache=build/'CMakeCache.txt'
        cache.write_text(f'CMAKE_HOME_DIRECTORY:INTERNAL={self.root}/embedded_sim/r4\nCMAKE_CACHEFILE_DIR:INTERNAL={build}\n')
        result=subprocess.run(['bash',str(self.root/'sim.sh'),VERSION,'build'],env=env,capture_output=True,text=True,timeout=5)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertTrue(cache.exists());self.assertFalse(list((self.root/'build').glob(VERSION+'.uploaded_*')))
        cache.unlink();build.rmdir()
        outside=self.root/'outside_build';outside.mkdir()
        (outside/'CMakeCache.txt').write_text('CMAKE_HOME_DIRECTORY:INTERNAL=/foreign/source\n')
        build.symlink_to(outside,target_is_directory=True)
        result=subprocess.run(['bash',str(self.root/'sim.sh'),VERSION,'build'],env=env,capture_output=True,text=True,timeout=5)
        self.assertNotEqual(result.returncode,0)
        self.assertTrue(build.is_symlink());self.assertTrue((outside/'CMakeCache.txt').exists())
        self.assertFalse(list((self.root/'build').glob(VERSION+'.uploaded_*')))


if __name__=='__main__':unittest.main()
