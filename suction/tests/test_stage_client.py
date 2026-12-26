# 功能与用途：自动化回归：检查吸盘的单足吸盘分段客户端及已有IPC契约，用于板端或隔离测试环境中的功能验证。
"""Stage CLI contracts; mock the existing IPC client, never open a UART."""
import contextlib
import io
import json
from unittest.mock import patch
import unittest

from suction_app import stage_cli
from suction_app.manual_config import TEMPLATE, load_settings
from suction_app.protocol import SensorError
from suction_app.stage_control import load_policy


class StageClient(unittest.TestCase):
    def setUp(self):
        self.settings = load_settings(TEMPLATE)
        self.stage = dict(available=True,revision=1,session='service',run=1,state_revision=7,
                          policy_sha256=load_policy().sha256,active=True,body_ready=True,swing_ready=False)
        self.current = dict(stage_control_revision=1,stage=self.stage)
        self.output = contextlib.redirect_stdout(io.StringIO());self.output.__enter__()
        self.addCleanup(self.output.__exit__,None,None,None)

    def execute(self, arguments, side_effect=None):
        with patch('suction_app.manual.call', side_effect=side_effect, return_value=dict(ok=True,status=self.current)) as call, \
                patch.object(stage_cli,'load_settings',return_value=self.settings):
            stage_cli.run(arguments+['--json'])
            return call.call_args_list

    def test_attach_and_release_carry_current_identity_and_never_address_a_motor(self):
        for command in ('attach','release'):
            calls = self.execute([command,'4'])
            self.assertEqual(len(calls),2)
            args = calls[1].args
            self.assertEqual(args[:3],('suction_stage',[4],self.settings))
            self.assertEqual(args[3]['stage_session'],'service')
            self.assertEqual(args[3]['stage_run'],1)
            self.assertEqual(args[3]['stage_state_revision'],7)
            self.assertEqual(args[3]['stage_command'],command)

    def test_prepare_selects_all_feet_and_cancel_is_an_explicit_zero_output_request(self):
        self.assertEqual(self.execute(['prepare'])[1].args[1],[4,8,12,16])
        self.assertEqual(self.execute(['cancel'])[1].args[1],[])

    def test_status_is_read_only(self):
        calls = self.execute(['status'])
        self.assertEqual(len(calls),1);self.assertEqual(calls[0].args,())

    def test_json_action_output_is_one_parseable_status_document(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.execute(['attach','4'])
        self.assertEqual(json.loads(output.getvalue()), self.current)

    def test_old_backend_and_invalid_release_are_rejected_without_output_request(self):
        self.current['stage_control_revision']=0
        with patch('suction_app.manual.call',return_value=dict(status=self.current)) as call:
            with self.assertRaises(SensorError):stage_cli.run(['prepare','--json'])
            self.assertEqual(call.call_count,1)
        with patch('suction_app.manual.call') as call:
            with self.assertRaises(SensorError):stage_cli.run(['release','all'])
            call.assert_not_called()

    def test_uncertain_command_result_is_not_retried_or_cleaned_up(self):
        with patch('suction_app.manual.call',side_effect=[dict(status=self.current),SensorError('unknown result')]) as call, \
                patch.object(stage_cli,'load_settings',return_value=self.settings):
            with self.assertRaises(SensorError):stage_cli.run(['release','4','--json'])
            self.assertEqual(call.call_count,2)

    def test_exiting_watch_does_not_send_cancel_off_or_any_output(self):
        with patch('suction_app.manual.call',side_effect=KeyboardInterrupt) as call:
            with self.assertRaises(KeyboardInterrupt):stage_cli.run(['watch'])
            self.assertEqual(call.call_count,1);self.assertEqual(call.call_args.args,())


if __name__ == '__main__':unittest.main()
