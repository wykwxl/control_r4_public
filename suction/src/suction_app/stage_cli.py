# 功能与用途：提供单足吸盘分段协议客户端，经现有后台查询和提交许可，不直接访问串口。
"""Explicit suction-only stage client. No motor commands and no serial owner."""
import argparse
import json
import math
import time

from .manual_config import IDS, LABELS, load_settings, selected_ids
from .protocol import SensorError
from .stage_control import STAGE_REVISION, finite, load_policy


def require_stage(current):
    value = current.get('stage', {})
    if current.get('stage_control_revision', 0) < STAGE_REVISION:
        raise SensorError('吸盘后台尚未加载分段功能；按说明显式更新并重启吸盘服务，不操作电机服务')
    if not value.get('available'):
        raise SensorError('吸盘分段参数未就绪：'+str(value.get('error', '请检查stage_control.json')))
    return value


def show(current):
    stage = require_stage(current)
    print(f"吸盘分段 phase={stage['phase']} run={stage['run']} revision={stage['state_revision']}", flush=True)
    print(f"四脚吸附就绪={stage['body_ready']}；指定脚排气及其余三脚吸附就绪={stage['swing_ready']}；只报告吸盘条件。", flush=True)
    if stage['parameters'].get('attach_hold_pressure_check_enabled', True) is False:
        print('抽气许可建立后不按当前压力数值撤销；首次/重新建压仍需−20kPa确认，有效新鲜反馈和泵阀检查保留。', flush=True)
    if stage['parameters'].get('release_positive_pressure_allowed', False):
        print('首次排气确认按残余负压判断：p≥−'+str(stage['parameters']['release_zero_tolerance_kpa'])+
              'kPa，允许正压；最低排气时长和新采样确认仍保留。', flush=True)
    if stage['parameters'].get('release_hold_pressure_check_enabled', True) is False:
        print('本次排气确认后，压力数值变化仅记录，不撤销许可；数据有效新鲜、泵阀与身份检查仍保留。', flush=True)
    for sid in IDS:
        cup, raw = stage['cups'][str(sid)], current['pressures'][str(sid)]
        p, age = raw.get('pressure_kpa'), raw.get('age_s')
        fresh = raw.get('valid') and raw.get('fresh') and not current.get('pressure_monitor_error')
        pressure = f'{p:+.1f}kPa age={age}s' if fresh and type(p) in (int, float) and math.isfinite(p) else '压力无效/陈旧'
        coils = current.get('coils')
        relay_age = current.get('relay_age_s')
        relay_valid = (coils is not None and not current.get('relay_error') and finite(relay_age) and
                       0 <= relay_age <= stage['parameters']['relay_max_age_seconds'])
        outputs = ('泵阀读回无效/陈旧' if not relay_valid else
                   f"泵={'ON' if coils[sid//4-1] else 'OFF'} 阀={'ON' if coils[sid//4+3] else 'OFF'}")
        elapsed = '-' if cup['elapsed_s'] is None else f"{cup['elapsed_s']:.2f}s"
        print(f"ID{sid} {LABELS[sid]} | {pressure} | {outputs} | {cup['phase']} ready={cup['ready']} elapsed={elapsed} samples={cup['valid_samples']}", flush=True)
        if cup.get('reason'):
            print('  '+cup['reason'], flush=True)
    if stage.get('fault'):
        print('分段故障锁存：'+stage['fault'], flush=True)
    if stage.get('cancelled'):
        print('分段许可已取消，输出保持；重新开始需明确prepare。', flush=True)
    print('本入口不触发电机动作；抽气/排气持续到下一条明确输出命令。', flush=True)


def run(arguments=None):
    from .manual import call
    parser = argparse.ArgumentParser(description='第二阶段：独立吸盘分段控制和反馈就绪，不驱动电机')
    parser.add_argument('action', nargs='?', default='status', choices=('prepare', 'attach', 'release', 'cancel', 'status', 'watch'))
    parser.add_argument('ids', nargs='*', help='attach选择4/8/12/16或all；release仅选择单个ID')
    parser.add_argument('--json', action='store_true', help='输出完整状态JSON')
    args = parser.parse_args(arguments)
    if args.action in ('attach', 'release'):
        ids = selected_ids(args.ids)
        if args.action == 'release' and len(ids) != 1:
            raise SensorError('release仅选择单脚')
    else:
        if args.ids:
            raise SensorError('仅attach/release接受ID')
        ids = list(IDS) if args.action == 'prepare' else []
    def display(current):
        require_stage(current)
        print(json.dumps(current, ensure_ascii=False, indent=2), flush=True) if args.json else show(current)
    if args.action == 'watch':
        if not args.json:
            print('Ctrl+C只退出显示；不关泵、不关阀、不发送电机动作。', flush=True)
        while True:
            display(call()['status'])
            time.sleep(.3)
    current = call()['status']
    stage = require_stage(current)
    if args.action == 'status':
        display(current)
        return 0
    policy = load_policy()
    if stage.get('policy_sha256') != policy.sha256:
        raise SensorError('分段参数文件与后台加载版本不符；未发动作，按说明显式重启吸盘后台')
    fields = dict(stage_command=args.action, stage_session=stage['session'], stage_run=stage['run'],
                  stage_state_revision=stage['state_revision'], stage_policy_sha256=policy.sha256)
    # The shared manual transport checks hardware config identity too. A
    # timeout is not retried: the relay transaction might already be applied.
    reply = call('suction_stage', ids, load_settings(), fields)
    if not args.json:
        print('吸盘分段指令已处理；压力确认在后台持续更新，不自动切换下一脚。', flush=True)
    display(reply['status'])
    return 0
