#!/usr/bin/env python3
# 功能与用途：单足联合控制命令入口，提供检查、人工测试、状态、停止与许可清理。
"""TQ3588 entry for the four-step R5_1 combined trial."""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'suction/src'))

from coordination.pid_capture import PID_BASELINE, PID_DEFAULT_VARIANT, PID_VARIANT_LABELS, require_pid_trial_motor

PHASE = dict(IDLE='空闲', CHECKING='检查缓存及两侧起始状态', STARTING='已提交', PRECHECK='核对起始状态', START_MOTOR='电机起步',
             POSITIONING='过渡到初始保持姿态', SEND_PREPARE='下发四杯抽气', BUILD_FOUR='四杯建压',
             START_BODY='放行推身', BODY_SHIFT='推身及停稳', SEND_RELEASE='下发目标脚排气',
             VENT_FL='左前排气及三脚支撑确认', START_SWING='放行目标腿摆动', SWING_FL='左前摆腿及落脚',
             VENT_LEG='目标脚排气及三脚支撑确认', SWING_LEG='目标腿摆动及落脚', REATTACH_LEG='落脚后恢复四脚吸附',
             SEND_ATTACH='下发落脚抽气', REATTACH_FL='恢复四脚吸附', COMPLETE='所选联合动作完成',
             BODY_OBSERVE='四吸推身后保持观察', BODY_TEST_DONE='推身试验动作结束，正在取消后续许可',
             BODY_HOLD_CHECK='核对电机保持与四泵抽气', BODY_TEST_COMPLETE='四吸推身试验结束',
             MANUAL_WAIT='等待人工Enter', MANUAL_STEP_DONE='本段已完成，保持',
             STOPPED='联合任务已停止', FAULT='联合故障锁存', INTERRUPTED='联合进程异常退出')


def display(state, as_json):
    if as_json:
        print(json.dumps(state, ensure_ascii=False, indent=2), flush=True)
        return
    phase = state['phase']
    print(f"{PHASE.get(phase,phase)}  job={state.get('job','-')}  phase={phase}", flush=True)
    if state.get('swing_advance'):
        print('单足 · 70°随腿推进（P003），独立14段任务', flush=True)
    elif state.get('left_rear'):
        print('左后单腿70°试验档', flush=True)
    elif state.get('pid_trial'):
        label = PID_VARIANT_LABELS[state.get('pid_variant', PID_BASELINE)]
        print(f'单足 · 四腿 70° PID 采集 · {label}', flush=True)
    elif state.get('lift_profile') == 'lift70':
        print('单足70°抬腿试验档',flush=True)
    if phase == 'STARTING':
        if state.get('mode') == 'manual_free':
            print('自由联合任务已提交。按Enter放行准备姿态，重新连接用combined-free manual。', flush=True)
        elif state.get('mode') in ('manual_one_leg','manual_four_legs','manual_single_swing'):
            print('人工任务已提交；准备姿态也需Enter放行，重新连接用combined manual。', flush=True)
        else:
            print('后台任务已提交；接着用 combined watch 查看本轮进度，无需重复启动。', flush=True)
    if 'manual' in state:
        current = state['manual']
        print(f"人工步骤{current['step']+1}/{current.get('total_steps',6)}：{current['label']}；状态={current['state']}；Enter就绪={current['ready']}", flush=True)
        if current.get('block_reason'):
            print(current['block_reason'], flush=True)
    if 'motor' in state:
        motor_state, gas = state['motor'], state['suction']
        print(f"任务末次采样：电机 {motor_state['state']}  gate={motor_state['stage_gate']}  index={motor_state['index']}  "
              f"四脚吸盘许可={gas['body_ready']}  指定脚排气及三支撑许可={gas['swing_ready']}")
    if phase == 'BODY_TEST_COMPLETE':
        print('已核对电机保持、四泵ON/四阀OFF及四杯有效反馈；分段许可已取消，不能用stage next抬腿。')
    for key in ('reason', 'motor_hold', 'suction_cancel', 'log'):
        if state.get(key):
            print(state[key], flush=True)


def main(arguments=None):
    parser = argparse.ArgumentParser(description='R5_1 人工四腿接力联合试验')
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('prepare','check','manual-start','manual','status','watch','stop','test'):
        cmd = commands.add_parser(name)
        if name != 'test':
            cmd.add_argument('--json', action='store_true')
        if name in ('prepare','check','manual-start'):
            cmd.add_argument('--steps', type=int, choices=(4,), default=4, help='四腿一轮，默认4步')
            cmd.add_argument('--swing-advance', action='store_true', help='独立P003单足70°随腿推进任务')
            cmd.add_argument('--lift70', action='store_true', help='选择单足70°抬腿试验档')
            cmd.add_argument('--pid-trial', action='store_true', help='使用同一70°参考的独立PID采集档')
            cmd.add_argument('--pid-variant', choices=tuple(PID_VARIANT_LABELS),
                             help='仅随--pid-trial使用，默认J2/J6/J14上摆反向偏置均减弱35%，各上限1.80 N·m')
        if name == 'manual-start':
            cmd.add_argument('--auto-advance', action='store_true', help='默认四腿接力的准备姿态与四吸推身自动放行')
            admission = cmd.add_mutually_exclusive_group(required=True)
            admission.add_argument('--supported-test', action='store_true', help='水平地面独立承托下人工试验；不认定密封几何验收')
            admission.add_argument('--max-foot-error-mm', type=float, help='已实测现场允许位移，毫米')
        if name == 'check':
            cmd.add_argument('--cache-only', action='store_true', help='仅读轨迹缓存和几何记录')
            cmd.add_argument('--max-foot-error-mm', type=float, help='现场确认的吸附足端允许位移，毫米')
        if name == 'test':
            cmd.add_argument('--native-pty', action='store_true', help='维护窗口使用原生R5后台和四路虚拟电机')
    export = commands.add_parser('pid-export', help='导出已结束的70° PID采集任务和原生电机采样')
    export.add_argument('--job', help='指定任务ID，默认选择最近一次PID采集')
    args = parser.parse_args(arguments)
    if getattr(args, 'swing_advance', False) and (
            args.lift70 or args.pid_trial or args.pid_variant is not None or getattr(args, 'auto_advance', False)):
        parser.error('--swing-advance 使用独立P003参考，不混用--lift70、PID或自动推进')
    if args.command == 'prepare':
        if not args.swing_advance or args.lift70 or args.pid_trial or args.pid_variant is not None:
            parser.error('combined prepare 仅用于 --swing-advance，原缓存仍用原准备入口')
        from embedded_sim.r5.single_swing import adapter
        print(adapter.prepared(4, generate=True), flush=True)
        return 0
    if getattr(args, 'pid_variant', None) is not None and not args.pid_trial:
        parser.error('--pid-variant 只用于 --pid-trial')
    if args.command == 'test':
        import unittest
        tests = str(ROOT/'coordination/tests')
        if args.native_pty:
            import subprocess
            from controllers.r5 import service
            unit = subprocess.run(['systemctl','is-active',service.UNIT], capture_output=True, text=True)
            if unit.stdout.strip() not in ('inactive','failed','unknown') or Path(service.SOCKET).exists():
                raise RuntimeError('原生PTY检查请使用R5实机服务已停止的维护窗口')
            service.require_preparation_idle()
            sys.path.insert(0, tests)
            import native_trial
            suite = native_trial.suite()
        else:
            suite = unittest.defaultTestLoader.discover(tests)
        if not suite.countTestCases():
            raise RuntimeError('联合控制检查未发现用例')
        return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    if args.command == 'pid-export':
        from coordination.pid_capture import PID_LOG_DIR, export_capture
        print(export_capture(ROOT, ROOT/PID_LOG_DIR, args.job), flush=True)
        return 0
    from coordination import job
    from coordination.board import Board, load_plan, load_single_swing_plan, require_single_swing_motor
    if args.command in ('manual-start','manual'):
        from coordination import manual_ui
        if not args.json:
            manual_ui.require_terminal()
        if args.command == 'manual-start':
            options = {'auto_advance': True} if args.auto_advance else {}
            if args.swing_advance:
                options['swing_advance'] = True
            if args.pid_trial:
                options['pid_trial'] = True
                if args.pid_variant is not None:
                    options['pid_variant'] = args.pid_variant
            state = job.start(args.max_foot_error_mm, manual=True, supported_test=args.supported_test,
                              steps=args.steps, lift70=args.lift70 or args.pid_trial, **options)
        else:
            state = job.status()
        display(state, args.json)
        return 0 if args.json else manual_ui.control(expected_job=state.get('job'))
    if args.command == 'check':
        lift70 = args.lift70 or args.pid_trial
        plan = load_single_swing_plan() if args.swing_advance else load_plan(args.steps, lift70=lift70)
        info = dict(steps=args.steps, cache=plan.path, csv_sha256=plan.sha, boundary_indices=list(plan.indices),
                    simulated_foot_drift_mm=1000*plan.geometry['measured_support_drift_m'],
                    simulated_ik_residual_mm=1000*plan.geometry['max_body_ik_residual_m'],
                    anchor_mutation_m=plan.geometry['anchor_mutation_m'],
                    hold_body_reference_drift=plan.geometry['hold_body_reference_drift'],
                    site_allowance_mm=args.max_foot_error_mm, geometry='待现场允许位移', live_preflight='待检查')
        if lift70:
            info.update(lift_profile='lift70', lift_joint_peaks_deg=plan.lift_joint_peaks_deg)
        if args.swing_advance:
            info.update(profile='r5_single_swing', swing_advance=True, motor_parameter_profile='P003',
                        manual_steps=14, lift_joint_peaks_deg=plan.lift_joint_peaks_deg,
                        all_support_body_advance=False, body_advance_during_swing=True)
        if args.pid_trial:
            info.update(pid_trial=True, pid_variant=args.pid_variant or PID_DEFAULT_VARIANT)
        try:
            if args.max_foot_error_mm is not None:
                plan.check_allowance(args.max_foot_error_mm)
                info['geometry'] = '缓存数值在所给限值内'
            if not args.cache_only:
                with Board.installed() as board:
                    anchor, motor_state, gas = board.preflight()
                if args.pid_trial:
                    require_pid_trial_motor(motor_state, info['pid_variant'])
                if args.swing_advance:
                    require_single_swing_motor(motor_state)
                info.update(live_preflight='起始状态就绪', sessions=anchor, motor_state=motor_state['state'],
                            suction_state=gas['stage']['phase'])
        except Exception as error:
            info['check_error'] = str(error)
            raise
        finally:
            print(json.dumps(info, ensure_ascii=False, indent=2), flush=True)
        return 0
    if args.command == 'stop':
        state = job.stop()
        display(state, args.json)
        confirmed = job.stop_confirmed(state)
        if confirmed and state['phase'] == 'FAULT' and not args.json:
            print('故障为本轮记录，联合推进已结束。请核对脱附与泵阀状态后恢复。')
        return int(not confirmed)
    state = job.status()
    token = state.get('job')
    while True:
        display(state, args.json)
        if args.command != 'watch' or not state['active']:
            return 1 if state['phase'] in ('FAULT','INTERRUPTED') else 0
        time.sleep(.35)
        state = job.status()
        if state.get('job') != token:
            print('已切换至另一任务，原任务显示结束')
            return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('已退出客户端。查看联合任务用 combined status，停止联合推进用 combined stop。')
        sys.exit(130)
    except Exception as error:
        print('联合控制 '+str(error), file=sys.stderr)
        sys.exit(1)
