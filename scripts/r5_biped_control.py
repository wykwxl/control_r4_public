#!/usr/bin/env python3
# 功能与用途：提供独立双足电机分段缓存和人工放行命令；吸盘联动由combined-biped协调器负责。
"""Independent motor-only pair stages. No suction I/O or service startup."""
import argparse
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from embedded_sim.r5.biped import g2_cache

LABELS = {'A': '左前＋右后', 'B': '右前＋左后'}


def selected_swing(lift_deg, swing_deg):
    if lift_deg == 60:
        if swing_deg == 40:
            raise ValueError('双足60°/40°档已合并，请使用60°/25°')
        if swing_deg is None:
            return 25
    return swing_deg


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def require_stage(api, state):
    api.require_family(state)
    api.require_fault_policy(state)
    if state.get('r5_biped_stages_supported') is not True or state.get('biped_stage_revision', 0) < 1:
        raise RuntimeError('后台未加载独立双足分段；承托后显式service-stop、板端R5 hw build并重启，当前控制未改动')


def show(state):
    print(f"state={state['state']} profile={state.get('stage_profile', 'none')} index={state.get('index')} "
          f"run={state.get('stage_run')} gate={state.get('stage_gate')} ready={state.get('stage_ready', False)}", flush=True)
    print('本入口仅电机分段；吸盘联动使用combined-biped。计划支撑和电机停稳不代表实测接触/承载。', flush=True)
    if state.get('stage_profile') != 'r5_biped':
        print('当前没有双足分段任务；其他任务不接管。', flush=True)
    elif state.get('fault_hold'):
        print('FAULT_HOLD：'+str(state.get('fault_reason'))+'；不允许继续。', flush=True)
    elif state.get('stage_cancelled'):
        print('本次双足分段已取消，不能用next恢复；当前保持。', flush=True)
    elif state['state'] == 'STAGE_BLOCKED':
        print('双足边界停稳超时，保持当前目标，不自动重试或继续。', flush=True)
    elif state['state'] == 'STAGE_COMPLETE':
        print('双足所选周期已完成，末态持续保持，不自动回零或撤力。', flush=True)
    elif state['state'] == 'STAGE_WAIT' and state.get('stage_kind') == 'complete':
        print('原始源帧已送完，末态正在按现有电机停稳门收敛，尚未确认完成。', flush=True)
    elif state.get('stage_next_group') in LABELS:
        group = state['stage_next_group']
        print('下一组：'+group+'（'+LABELS[group]+'）；等待biped next显式放行，完整组动作中途不暂停。', flush=True)
    if state.get('request_error'):
        print('请求/边界提示：'+state['request_error'], flush=True)


def watch(api, until_gate=False, previous_gate=None):
    print('Ctrl+C仅退出显示，后台继续保持；未自动放行或控制吸盘。', flush=True)
    deadline = time.monotonic()+90
    try:
        while True:
            state = api.status()
            require_stage(api, state)
            show(state)
            if until_gate:
                if state.get('stage_profile') != 'r5_biped' or state.get('fault_hold') or state.get('stage_cancelled') or state['state'] == 'STAGE_BLOCKED':
                    return 1
                changed = previous_gate is None or state.get('stage_gate') != previous_gate
                if state['state'] == 'STAGE_COMPLETE' or changed and state.get('stage_ready'):
                    return 0
                if time.monotonic() > deadline:
                    raise RuntimeError('等待双足边界超时；后台保持，请检查status/logs，不自动重发')
            time.sleep(.5)
    except KeyboardInterrupt:
        return 0


def main(arguments=None):
    parser = argparse.ArgumentParser(description='R5双足仅电机分段；吸盘联动使用combined-biped独立入口')
    parser.add_argument('action', nargs='?', default='status', choices=('prepare', 'start', 'next', 'status', 'watch', 'hold'))
    parser.add_argument('--cycles', type=int, choices=(2, 4, 8))
    parser.add_argument('--lift-angle-deg', type=int, choices=(35, 60), help='J2参考幅值，默认35°')
    parser.add_argument('--j1-swing-deg', type=int, choices=(25, 40), help='J1摆动幅值，35°抬腿配40°，60°抬腿配25°')
    parser.add_argument('--timing', choices=(g2_cache.TIMING,), help='G2半周期4.5秒，J2 60°/J1 25°')
    parser.add_argument('--supported-test', action='store_true', help='独立承托、足端已脱附且气路OFF的电机测试')
    parser.add_argument('--no-watch', action='store_true')
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args(arguments)
    if (any(value is not None for value in (args.cycles, args.lift_angle_deg, args.j1_swing_deg, args.timing)) and
            args.action not in ('prepare', 'start')):
        raise RuntimeError('--cycles、--lift-angle-deg、--j1-swing-deg和--timing只用于双足prepare/start')
    if args.json and args.action != 'status':
        raise RuntimeError('--json只用于双足status')
    swing_deg = selected_swing(args.lift_angle_deg, args.j1_swing_deg)
    api = load('r5_biped_service', ROOT/'controllers/r5/service.py')
    if args.action == 'prepare':
        api.require_preparation_idle()
        print('显式准备双足独立分段缓存；不编译、不控制电机或吸盘。', flush=True)
        path = g2_cache.prepared(args.cycles or 2, generate=True, lift_deg=args.lift_angle_deg,
                                swing_deg=swing_deg, timing=args.timing)
        meta = json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        print(path)
        print(f"J2参考幅值：{meta['j2_lift_deg']}°")
        print(f"J1摆动幅值：{meta['j1_swing_deg']}°")
        if args.timing:
            print(f"G2半周期：4.5s，源帧数：{meta['rows']}，CSV SHA-256：{meta['csv_sha256']}")
        print('等待点索引：'+str([gate['after_index'] for gate in meta['boundaries']]))
        return 0
    if args.action in ('start', 'next') and not args.supported_test:
        raise RuntimeError('双足目前仅电机分段；独立承托、足端脱附且泵阀OFF后使用--supported-test；未发送动作')
    state = api.status()
    require_stage(api, state)
    if args.action == 'status':
        print(json.dumps(state, ensure_ascii=False, indent=2)) if args.json else show(state)
        return 0
    if args.action == 'watch':
        return watch(api)
    if args.action == 'hold':
        if state.get('stage_profile') != 'r5_biped':
            raise RuntimeError('当前不是双足任务；本入口不取消其他任务')
        print(api.call('hold'))
        return 0
    if state.get('fault_hold') or state.get('request_error'):
        raise RuntimeError('电机已故障或存在请求错误，不能开始/继续双足分段；当前保持')
    if args.action == 'start':
        if state.get('stage_active') or not state.get('ready') or not state.get('home_verified') or state['state'] != 'WAIT':
            raise RuntimeError('双足开始前须完成HOME至WAIT，且无其他动作/分段任务；不会自动回零或使能')
        if args.timing and state.get('biped_stage_revision', 0) < g2_cache.REVISION:
            raise RuntimeError('电机后台尚未加载新版G2轨迹校验；请在维护窗口重编并重新启动R5服务')
        count = args.cycles or 2
        path = g2_cache.prepared(count, lift_deg=args.lift_angle_deg, swing_deg=swing_deg, timing=args.timing)
        action = 'biped-start-g2' if args.timing else 'biped-start'
        command, previous_gate = f'{action} {count} {path}', None
    else:
        if state.get('stage_profile') != 'r5_biped' or not state.get('stage_active') or not state.get('stage_ready'):
            raise RuntimeError('当前没有就绪的双足等待点；未发送继续')
        command = f"biped-next {state['stage_session']} {state['stage_run']} {state['stage_gate']}"
        previous_gate = state['stage_gate']
    print(api.call(command), flush=True)
    return watch(api, True, previous_gate) if sys.stdout.isatty() and not args.no_watch else 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print('R5双足分段：'+str(error), file=sys.stderr)
        sys.exit(1)
