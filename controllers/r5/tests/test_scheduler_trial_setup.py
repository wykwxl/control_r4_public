# 功能与用途：自动化回归：检查控制器的临时目录与假systemctl下的调度试验配置，用于板端或隔离测试环境中的功能验证。
"""Temporary-file / fake-systemctl checks. No service or scheduling changes."""
from contextlib import nullcontext
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('scheduler_trial_setup', ROOT/'scripts/r5_scheduler_trial.py')
trial = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trial)


class SchedulerTrialSetup(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        folder = Path(temporary.name)
        self.drop = folder/(trial.UNIT+'.d')/'90-control-r4-scheduler-trial.conf'
        self.info = dict(LoadState='loaded', ActiveState='inactive', SubState='dead', MainPID='0',
                         WorkingDirectory=str(trial.ROOT),
                         ExecStart='{ path='+str(trial.BINARY)+' ; argv[]='+str(trial.BINARY)+
                                   ' home --socket /run/im6014-R5.sock ; }', Environment='PYTHONUNBUFFERED=1')
        self.calls = []
        self.revision = 1
        self.bad_readback = False
        self.reload_fails_once = False
        for name, value in (('RUNTIME_ROOT', folder), ('DROP_IN', self.drop),
                            ('mutation_lock', nullcontext), ('unit_info', lambda:dict(self.info)),
                            ('run', self.fake_run)):
            patcher = patch.object(trial, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def fake_run(self, arguments):
        self.calls.append(arguments)
        if arguments == [str(trial.BINARY), 'capabilities']:
            return json.dumps(dict(model_family='R5', scheduler_trial_revision=self.revision))
        if arguments == ['systemctl', 'daemon-reload']:
            if self.reload_fails_once:
                self.reload_fails_once = False
                raise RuntimeError('fake reload failure')
            value = self.drop.read_text().split(trial.ENV_KEY+'=',1)[1].strip() if self.drop.exists() else None
            if self.bad_readback:
                self.bad_readback = False
                value = '19'
            self.info['Environment'] = 'PYTHONUNBUFFERED=1'+(' '+trial.ENV_KEY+'='+value if value else '')
            return ''
        raise AssertionError('unexpected command (no service start/stop/build allowed): '+repr(arguments))

    def test_enable_disable_only_own_runtime_file(self):
        trial.enable()
        self.assertIn(trial.ENV_KEY+'=10', self.drop.read_text())
        unrelated = self.drop.parent/'20-unrelated.conf'
        unrelated.write_text('[Service]\nNice=0\n')
        trial.disable()
        self.assertFalse(self.drop.exists())
        self.assertTrue(unrelated.exists())
        self.assertEqual(self.info['Environment'], 'PYTHONUNBUFFERED=1')

    def test_active_or_wrong_project_rejected(self):
        self.info.update(ActiveState='active', MainPID='99')
        with self.assertRaisesRegex(RuntimeError, '仍在运行'):
            trial.enable()
        self.info.update(ActiveState='inactive', MainPID='0', WorkingDirectory='/tmp/wrong-project')
        with self.assertRaisesRegex(RuntimeError, '工作目录'):
            trial.enable()
        self.assertEqual(self.calls, [])
        self.assertFalse(self.drop.exists())

    def test_unmanaged_and_external_environment_not_overwritten(self):
        self.drop.parent.mkdir(parents=True)
        self.drop.write_text('not our configuration')
        with self.assertRaisesRegex(RuntimeError, '不是本工具'):
            trial.enable()
        with self.assertRaisesRegex(RuntimeError, '不是本工具'):
            trial.disable()
        self.assertEqual(self.drop.read_text(), 'not our configuration')
        self.drop.unlink()
        self.info['Environment'] += ' '+trial.ENV_KEY+'=5'
        with self.assertRaisesRegex(RuntimeError, '其他配置'):
            trial.enable()

    def test_old_binary_and_bad_priority_refused(self):
        self.revision = 0
        with self.assertRaisesRegex(RuntimeError, '未加载'):
            trial.enable()
        for value in (-1, 0, 21):
            with self.assertRaises(RuntimeError):
                trial.enable(value)
        self.assertFalse(self.drop.exists())

    def test_failed_reload_and_readback_restore_previous_configuration(self):
        self.reload_fails_once = True
        with self.assertRaisesRegex(RuntimeError, 'reload failure'):
            trial.enable()
        self.assertFalse(self.drop.exists())
        trial.enable(10)
        original = self.drop.read_text()
        self.bad_readback = True
        with self.assertRaisesRegex(RuntimeError, '读回不符'):
            trial.enable(11)
        self.assertEqual(self.drop.read_text(), original)
        self.assertEqual(trial.environment(self.info)[trial.ENV_KEY], '10')

    def test_parent_symlink_not_followed(self):
        outside = self.drop.parent.parent/'outside'
        outside.mkdir()
        self.drop.parent.symlink_to(outside, target_is_directory=True)
        with self.assertRaisesRegex(RuntimeError, '符号链接'):
            trial.enable()
        self.assertFalse((outside/self.drop.name).exists())


if __name__ == '__main__':
    unittest.main()
