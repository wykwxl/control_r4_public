#!/usr/bin/env python3
# 功能与用途：提供R5_1单足分段参考准备、启动、继续、状态与保持命令，通过既有电机后台执行。
"""R5_1 stage client. Explicit maintenance/start/continuation; never owns serial ports."""
import argparse
import importlib.util
import json
from pathlib import Path
import sys
import time
import subprocess

ROOT=Path(__file__).resolve().parents[1]
LEGS=('左前','右前','左后','右后')


def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module


def require_stage(api,value):
    api.require_family(value);api.require_fault_policy(value)
    if value.get('stage_profile')=='r5_biped':
        raise RuntimeError('当前是独立双足任务，请使用R5 hw biped status/next/hold；单足接口不接管')
    if not value.get('r5_single_leg_stages_supported') or value.get('stage_control_revision',0)<1:
        raise RuntimeError('后台未加载R5_1分段功能；先承托并显式service-stop，板端R5 hw build后重新启动；当前控制未改变')


def show(value):
    kind=value.get('stage_kind','none');leg=value.get('stage_next_leg',-1)
    print(f"state={value['state']} stage={kind} source_index={value.get('index')} run={value.get('stage_run')} gate={value.get('stage_gate')}",flush=True)
    print('电机边界就绪='+str(value.get('stage_ready',False)),flush=True)
    if value.get('fault_hold'):print('FAULT_HOLD：'+value.get('fault_reason','')+'；不再继续分段。',flush=True)
    elif value.get('stage_cancelled'):print('本次分段已取消，不能用next恢复；电机按当前保持状态控制。',flush=True)
    elif value['state']=='STAGE_COMPLETE':print('所选单腿次数已完成，保持末态，不自动推身或回零。',flush=True)
    elif value['state']=='CSV':print('正在执行当前运动段，完成后保持。',flush=True)
    elif kind in ('ready_for_body','landed_before_body'):
        print('下一段：机身前移；当前保持，等待stage next。',flush=True)
    elif kind=='body_done_before_lift':
        foot=LEGS[leg] if 0<=leg<4 else '下一'
        print('下一段：'+foot+'腿连续抬起、前摆、下降和落脚收敛；等待stage next。',flush=True)
    if value.get('request_error'):print('请求/边界提示：'+value['request_error'],flush=True)


def watch(api,until_gate=False,previous_gate=None):
    print('Ctrl+C仅退出显示，不撤力、不继续动作。',flush=True)
    deadline=time.monotonic()+90
    try:
        while True:
            value=api.status();require_stage(api,value);show(value)
            failed=value.get('fault_hold') or value.get('stage_cancelled') or value['state']=='STAGE_BLOCKED'
            if until_gate and failed:return 1
            changed=previous_gate is None or value.get('stage_gate')!=previous_gate
            if until_gate and (value['state']=='STAGE_COMPLETE' or changed and value.get('stage_ready')):return 0
            if until_gate and time.monotonic()>deadline:
                raise RuntimeError('等待分段边界超时；客户端退出，后台状态保留，请检查status/logs，不自动重发请求')
            time.sleep(.5)
    except KeyboardInterrupt:return 0


def main(arguments=None):
    parser=argparse.ArgumentParser(description='R5_1分段前进：独立承托下逐段验证电机')
    parser.add_argument('action',nargs='?',default='status',choices=('prepare','start','next','status','watch','hold'))
    parser.add_argument('--steps',type=int)
    parser.add_argument('--lift70',action='store_true',help='选择单足70°抬腿试验档')
    parser.add_argument('--no-watch',action='store_true')
    args=parser.parse_args(arguments)
    if args.steps is not None and (args.action not in ('prepare','start') or not 1<=args.steps<=1000000):
        raise RuntimeError('--steps只用于prepare/start，范围1～1000000次单腿摆动')
    if args.lift70 and args.action not in ('prepare','start'):
        raise RuntimeError('--lift70只用于单足分段prepare/start')
    api=load('r5_stage_service',ROOT/'controllers/r5/service.py')
    if args.action=='prepare':
        api.require_preparation_idle()
        planner=load('r5_staged_adapter',ROOT/'embedded_sim/r5/R5_1/staged_adapter.py')
        print('显式生成分段参考；不编译、不向电机发送动作。',flush=True)
        path=planner.prepared(args.steps or 4,generate=True,lift70=args.lift70);print(path)
        meta=json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        if args.lift70:
            print('70°档摆腿第二关节参考峰值：'+str(meta['lift_joint_peaks_deg']),flush=True)
        print('仿真几何记录：'+meta.get('geometry_audit','未提供'),flush=True)
        print('分段参考已准备；实物分段动作仍需逐项验证。',flush=True)
        return 0
    value=api.status();require_stage(api,value)
    if args.action=='status':show(value);return 0
    if args.action=='watch':return watch(api)
    if args.action=='hold':print(api.call('hold'));return 0
    if value.get('fault_hold'):raise RuntimeError('后台已FAULT_HOLD，不能开始或继续分段；当前支撑保持，先处理故障')
    if args.action=='start':
        if value.get('stage_active') or not value.get('ready') or not value.get('home_verified') or value['state']!='WAIT':
            raise RuntimeError('分段开始前需完成HOME到WAIT，且无其他动作/分段任务；本指令不会自动回零或使能')
        planner=load('r5_staged_adapter',ROOT/'embedded_sim/r5/R5_1/staged_adapter.py')
        count=args.steps or 4;path=planner.prepared(count,generate=False,lift70=args.lift70)
        command=f'stage-start {count} {path}';previous_gate=None
    else:
        if not value.get('stage_active') or not value.get('stage_ready'):
            raise RuntimeError('当前没有就绪的分段等待点；未发送继续，请检查stage status')
        command=f"stage-next {value['stage_session']} {value['stage_run']} {value['stage_gate']}"
        previous_gate=value['stage_gate']
    # No retry on timeout: the command may already have been accepted.
    print(api.call(command),flush=True)
    return watch(api,True,previous_gate) if sys.stdout.isatty() and not args.no_watch else 0


if __name__=='__main__':
    try:sys.exit(main())
    except (OSError,ValueError,RuntimeError,subprocess.CalledProcessError) as error:
        print('R5_1分段：'+str(error),file=sys.stderr);sys.exit(1)
