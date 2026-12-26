#!/usr/bin/env python3
# 功能与用途：提供自由选腿联合任务的板端准备、预检、人工放行和停止入口。
import argparse
import csv
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'suction/src'))


def main(arguments=None):
    parser = argparse.ArgumentParser(description='R5自由选腿电机与吸盘联合控制')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('prepare-g20', help='停服时准备遥控器支持的方向与首腿组合')
    batch = commands.add_parser('prepare-v3', help='停服时按档位准备 V3 的前后左右和优化前进参考')
    batch.add_argument('--turn-profile', choices=('15','30'), required=True)
    batch.add_argument('--all-starts', action='store_true', help='包括该档已许可的其他首腿')
    commands.add_parser('check-baseline', help='只读核对原九组自由参考、100Hz轨迹及R5执行器等待点')
    for name in ('prepare', 'check', 'manual-start', 'manual', 'status', 'stop'):
        command = commands.add_parser(name)
        if name in ('prepare', 'check', 'manual-start'):
            command.add_argument('--keys', required=True, help='WSAD序列，可在方向前指定1～4号首腿，例如2w4s')
            command.add_argument('--turn-profile', choices=('10','15','30'), default='10', help='10 原自由，15/30 为 V3')
            command.add_argument('--speed', choices=('standard','optimized'), default='standard', help='优化档仅限 V3 前进')
        if name == 'check':
            command.add_argument('--cache-only', action='store_true')
        if name == 'manual-start':
            command.add_argument('--supported-test', required=True, action='store_true', help='水平地面独立承托')
        if name in ('manual-start', 'status', 'stop'):
            command.add_argument('--json', action='store_true')
    args = parser.parse_args(arguments)
    if sys.platform != 'linux':
        raise RuntimeError('请在TQ3588板端运行自由选腿联合命令')

    from coordination import free_plan, job, manual_ui
    from coordination.board import Board
    from coordination.cli import display
    from coordination.ownership import control_lock
    from coordination.sequence import require

    if args.command == 'check-baseline':
        for keys in free_plan.BASELINE_KEYS:
            print(f'核对 {keys}', flush=True)
            request = free_plan.parse_keys(keys)
            plan = free_plan.load_plan(request, baseline_only=True)
            path = Path(plan.path)
            details = free_plan.csv_details(path, request)
            require(details == dict(rows=plan.rows, boundaries=list(plan.indices)),
                    f'{keys} 实际CSV行数或等待点与原清单不符')
            free_plan.check_native(path, request, details)
            require(free_plan.planner.digest(path) == plan.sha, f'{keys} 核对过程中轨迹已变化')
            print(f'  {path.parent.name}  {plan.rows} 帧，{plan.steps} 次摆腿，{len(plan.indices)} 个等待点')
        print('9/9 原自由参考与 R5 执行器核对通过，未启动服务或发送动作')
        return 0
    if args.command in ('prepare', 'check', 'manual-start'):
        if args.turn_profile == '10' and args.speed != 'standard':
            parser.error('优化前进须指定 --turn-profile 15 或 30')
        variant = None if args.turn_profile == '10' else args.turn_profile+'-'+args.speed
        request = free_plan.parse_keys(args.keys, variant)
        if variant and args.command != 'check' and not getattr(args, 'json', False):
            print(request.label, flush=True)
    if args.command == 'prepare-v3':
        with control_lock(exclusive=True):
            for speed in ('standard','optimized'):
                variant = args.turn_profile+'-'+speed
                for keys in free_plan.planner.V3_KEYS[variant]:
                    if not args.all_starts and keys not in ('1w','4s','1a','1d'):
                        continue
                    request = free_plan.parse_keys(keys, variant)
                    print(f'核对 {request.label} {keys}', flush=True)
                    print(free_plan.prepare(request), flush=True)
        print('所选 V3 参考已通过轨迹和 R5 原生校验，未发动作')
        return 0
    if args.command == 'prepare-g20':
        from controllers.r5 import service as motor
        from monitoring.catalog import FREE_KEYS

        errors = []
        with control_lock(exclusive=True):
            motor.require_preparation_idle()
            for keys in FREE_KEYS:
                print(f'准备 G20 {keys}', flush=True)
                try:
                    print(free_plan.prepare(free_plan.parse_keys(keys)), flush=True)
                except (OSError, ValueError, RuntimeError) as error:
                    errors.append(keys)
                    print(f'{keys} 准备失败。{error}', file=sys.stderr, flush=True)
        require(not errors, '仍待准备的G20参考 '+', '.join(errors))
        return 0
    if args.command == 'prepare':
        with control_lock(exclusive=True):
            print('生成并核对本轮100Hz参考', flush=True)
            print(free_plan.prepare(request), flush=True)
        return 0
    if args.command == 'check':
        plan = free_plan.load_plan(request)
        result = dict(profile=request.label, reference=plan.path, csv_sha256=plan.sha, commands=request.commands,
                      first_legs=[free_plan.LEGS[leg] for leg in request.round_starts],
                      swing_order=[free_plan.LEGS[leg] for leg in plan.order], swings=plan.steps,
                      boundary_indices=plan.indices, geometry=plan.geometry)
        if request.variant:
            result.update(variant=request.variant, speed_cap_deg_s=90, rows=plan.rows,
                          source_duration_s=(plan.rows-1)/100, manual_steps=2+3*plan.steps)
            if args.cache_only:
                with Path(plan.path).open(encoding='utf-8', newline='') as stream:
                    next(stream)
                    rows = csv.reader(stream)
                    next(rows)
                    result['peak_reference_deg_s'] = round(math.degrees(
                        max(abs(float(v)) for row in rows for v in row[19:35])), 5)
        if not args.cache_only:
            with control_lock(), Board.installed() as board:
                _, motor, _ = board.preflight()
                free_plan.require_motor(motor, request)
            result['live_preflight'] = '起始状态就绪'
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    if args.command == 'manual-start':
        if not args.json:
            manual_ui.require_terminal('combined-free')
        state = job.start_free(request)
        display(state, args.json)
        return 0 if args.json else manual_ui.control(expected_job=state['job'], free=True)

    state = job.status()
    if args.command == 'status':
        display(state, args.json)
        return 0
    require(state.get('mode') == 'manual_free', '当前任务不属于自由选腿联合控制')
    if args.command == 'manual':
        return manual_ui.control(expected_job=state['job'], free=True)
    stopped = job.stop(expected_job=state['job'])
    display(stopped, args.json)
    return int(not job.stop_confirmed(stopped))


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError) as error:
        print(f'自由选腿联合：{error}', file=sys.stderr, flush=True)
        sys.exit(1)
