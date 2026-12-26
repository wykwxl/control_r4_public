#!/usr/bin/env python3
# 功能与用途：双足独立联合控制命令入口，提供人工分组测试、状态、停止与吸盘许可清理。
"""Independent Enter-paced diagonal motor/suction trial; no implicit startup."""
import argparse
import json
from pathlib import Path
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'suction/src'))

from coordination import job, manual_ui
from coordination.biped_board import BipedBoard, load_plan
from coordination.biped_control import MODE, biped_program
from coordination.ownership import control_lock
from coordination.sequence import require
from embedded_sim.r5.biped.g2_cache import TIMING
from embedded_sim.r5.biped.staged_adapter import LIFT_ANGLES, SWING_ANGLES
from scripts.r5_biped_control import selected_swing
from suction_app.protocol import SensorError


def show(state, as_json=False):
    if state.get('mode') not in (None, MODE):
        if as_json:
            print(json.dumps(dict(phase='OTHER_PROFILE', active=state.get('active'), mode=state.get('mode'), job=state.get('job')), ensure_ascii=False, indent=2))
        else:
            print('共享硬件当前记录属于单足任务；双足入口未接管，请用combined status查看。')
        return
    if as_json:
        print(json.dumps(state, ensure_ascii=False, indent=2), flush=True)
        return
    print(f"双足联合 phase={state['phase']} job={state.get('job', '-')} cycles={state.get('cycles', '-')} "
          f"J2参考幅值={state.get('j2_lift_deg', '-')}° J1摆动幅值={state.get('j1_swing_deg', '-')}°", flush=True)
    if state['phase'] == 'STARTING':
        print('人工任务已提交，准备姿态也需Enter；重连使用combined-biped manual。', flush=True)
    current = state.get('manual')
    if current:
        print(f"第{current['step']+1}/{current['total_steps']}步：{current['label']}；Enter就绪={current['ready']}", flush=True)
    motor, gas = state.get('motor', {}), state.get('suction', {})
    if motor:
        print(f"任务末次采样：电机{motor['state']} gate={motor['stage_gate']} index={motor['index']} "
              f"组={motor.get('stage_group', '')} 下一组={motor.get('stage_next_group', '')}", flush=True)
        print(f"四杯吸附许可={gas.get('body_ready')}；双杯排气及另两杯就绪={gas.get('swing_ready')}", flush=True)
    for key in ('reason', 'motor_hold', 'suction_cancel', 'log'):
        if state.get(key):
            print(state[key], flush=True)


def main(arguments=None):
    parser = argparse.ArgumentParser(description='双足对角吸盘联动；独立承托下Enter逐段放行')
    commands = parser.add_subparsers(dest='action', required=True)
    for name in ('check', 'manual-start', 'manual', 'status', 'watch', 'stop', 'cancel', 'suction-status'):
        cmd = commands.add_parser(name)
        cmd.add_argument('--json', action='store_true')
        if name in ('check', 'manual-start'):
            cmd.add_argument('--cycles', type=int, choices=(2, 4, 8), default=2)
            cmd.add_argument('--lift-angle-deg', type=int, choices=LIFT_ANGLES, help='J2参考幅值，默认35°')
            cmd.add_argument('--j1-swing-deg', type=int, choices=SWING_ANGLES, help='J1摆动幅值，35°抬腿配40°，60°抬腿配25°')
            cmd.add_argument('--timing', choices=(TIMING,), help='G2半周期4.5秒，J2 60°/J1 25°')
        if name == 'check':
            cmd.add_argument('--cache-only', action='store_true')
        if name == 'manual-start':
            cmd.add_argument('--supported-test', action='store_true', required=True)
    args = parser.parse_args(arguments)
    if args.action in ('check', 'manual-start'):
        swing_deg = selected_swing(args.lift_angle_deg, args.j1_swing_deg)
    if args.action == 'suction-status':
        gas = BipedBoard.installed().gas_status()
        if args.json:
            print(json.dumps(gas, ensure_ascii=False, indent=2))
        else:
            stage = gas['stage']
            print(f"当前双足吸盘 phase={stage['phase']} run={stage['run']} group={stage['group']} released={stage['release_ids']}")
            print(f"泵阀缓存读回：{gas['coils']}；age={gas['relay_age_s']}s；error={gas['relay_error']}")
            for sid, cup in stage['cups'].items():
                raw = gas['pressures'][sid]
                print(f"ID{sid}: mode={cup['mode']} ready={cup['ready']} p={raw['pressure_kpa']}kPa valid={raw['valid']} fresh={raw['fresh']}")
            if stage['fault']:
                print('故障锁存：'+stage['fault'])
            if stage.get('last_fault'):
                print('历史故障：'+stage['last_fault'])
        return 0
    if args.action == 'check':
        plan = load_plan(args.cycles, lift_deg=args.lift_angle_deg, swing_deg=swing_deg, timing=args.timing)
        result = dict(profile='r5_biped', cycles=plan.cycles, j2_lift_deg=plan.lift_deg, j1_swing_deg=plan.swing_deg,
                      source_cache=plan.path, csv_sha256=plan.sha,
                      boundary_indices=list(plan.indices), manual_steps=len(biped_program(plan.cycles)),
                      suction_policy='existing_soft_cup_policy', contact_and_bearing='operator_confirmation_required',
                      live_preflight='待检查')
        if plan.timing:
            result.update(timing=plan.timing, half_period_s=4.5, rows=plan.rows)
        if not args.cache_only:
            with BipedBoard.installed() as board:
                anchor, motor, _ = board.preflight()
                plan.require_motor_timing(motor)
            result.update(live_preflight='起始状态就绪', sessions=anchor)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    if args.action in ('manual-start', 'manual'):
        if not args.json:
            manual_ui.require_terminal('combined-biped')
        state = (job.start(manual=True, supported_test=True, biped=True, cycles=args.cycles,
                           lift_deg=args.lift_angle_deg, swing_deg=swing_deg, biped_timing=args.timing)
                 if args.action == 'manual-start' else job.status())
        require(state.get('mode') == MODE, '当前没有双足人工任务；未连接或放行单足任务')
        show(state, args.json)
        return 0 if args.json else manual_ui.control(expected_job=state.get('job'), biped=True)
    state = job.status()
    if args.action == 'cancel':
        require(not state.get('active'), '联合任务仍活动，先用combined-biped stop停止推进')
        with control_lock():
            board = BipedBoard.installed()
            gas = board.gas_status()
            require(not gas.get('other_stage_active'), '单足吸盘分段仍活动；双足cancel不接管')
            reply = board.gas_action('cancel', [], gas, uuid.uuid4().hex)
            require(reply['result']['output_writes'] == 0, '取消双足许可时意外写输出')
        print(json.dumps(reply['status'], ensure_ascii=False, indent=2) if args.json else
              '双足吸盘许可已明确取消；泵阀输出未切换，历史故障保留在日志/last_fault。')
        return 0
    if args.action == 'stop':
        require(state.get('mode') == MODE, '当前不是双足任务；本入口未停止其他任务')
        state = job.stop(expected_job=state.get('job'))
        show(state, args.json)
        confirmed = job.stop_confirmed(state)
        if confirmed and state['phase'] == 'FAULT' and not args.json:
            print('故障为本轮记录，联合推进已结束。请核对脱附与泵阀状态后恢复。')
        return int(not confirmed)
    token = state.get('job')
    while True:
        show(state, args.json)
        if args.action != 'watch' or not state.get('active') or state.get('mode') != MODE:
            return int(state.get('mode') == MODE and state['phase'] in ('FAULT', 'INTERRUPTED'))
        time.sleep(.5)
        state = job.status()
        require(state.get('job') == token, '双足任务已结束或切换，watch未跟随其他任务')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('仅退出界面，后台任务与输出保持不变。')
        sys.exit(130)
    except (OSError, ValueError, RuntimeError, SensorError) as error:
        print('双足联合控制 '+str(error), file=sys.stderr)
        sys.exit(1)
