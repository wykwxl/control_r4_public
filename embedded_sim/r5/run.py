#!/usr/bin/env python3
# 功能与用途：分发R5模型、离线规划和显式硬件命令，为各R5步态选择独立入口。
"""R5 explicit model/action entry. Build and hardware routes are opt-in."""
import argparse
import json
import sys
from pathlib import Path
import os
import subprocess
from model import HERE, inspect_model


def main(arguments=None):
    # Route explicit hardware without importing any serial/backend module.
    arguments = list(sys.argv[1:] if arguments is None else arguments)
    if len(arguments)>1 and arguments[0]=='R5_1' and arguments[1] in (
            'online','online-build','online-check','online-test','online-info'):
        # Separate simulation source/binary; never replace r5_1_sim or r5ctl.
        path=HERE/'free_planner/run.py'
        os.execv(sys.executable,[sys.executable,str(path),*arguments[1:]])
        return 0
    if len(arguments)>1 and arguments[1]=='hw':
        if arguments[0] not in ('R5','R5_1','R5_2','R5_2-1'):
            raise RuntimeError('未知R5步态选择器')
        path=HERE.parents[1]/'controllers/r5/service.py'
        os.execv(sys.executable,[sys.executable,str(path),'--selector',arguments[0],*arguments[2:]])
        return 0
    parser = argparse.ArgumentParser(description='R5独立模型；R5_1单腿、R5_2直行、R5_2-1 WSAD')
    parser.add_argument('selector', choices=('R5', 'R5_1', 'R5_2', 'R5_2-1'))
    parser.add_argument('action', nargs='?', default='help')
    parser.add_argument('--torque', type=int, choices=(10, 15, 20), default=20,
                        help='选择交付XML文件版本；不修改实机预算')
    parser.add_argument('--direction',choices=('forward','backward','left','right'),default='forward')
    parser.add_argument('--cycles',type=int,choices=(1,2,4,6,8,12))
    parser.add_argument('--steps',type=int,help='R5_1单腿摆动次数，默认4次一轮')
    args = parser.parse_args(arguments)
    if args.selector=='R5_1' and args.cycles is not None:raise RuntimeError('R5_1使用--steps；--cycles留给对角步态')
    if args.selector=='R5_1' and args.action in ('prepare','export','gait','view') and args.torque!=20:raise RuntimeError('R5_1规划绑定当前R5 torque20 XML；--torque仅用于模型检查，不修改实机10 N·m预算')
    if args.steps is not None and (args.selector!='R5_1' or not 1<=args.steps<=1000000):raise RuntimeError('--steps只用于R5_1，范围1～1000000')
    if args.action in ('help', '--help', '-h'):
        print('新模型目录：'+str(HERE/'models'))
        print('结构/资源检查：bash sim.sh R5 model [--torque 10|15|20]')
        print('R5_1单腿前进/左右转：prepare/export/gait/view --direction forward|left|right --steps N；默认4次一轮。')
        print('独立自由首腿仿真：R5_1 online-build / online-test / online；构建在build/R5_free，不连接电机或吸盘。')
        print('R5_2为8秒直行抗内折对角步态；R5_2-1为7秒WSAD对角步态。')
        print('显式构建：R5 hw build；离线准备：R5_2-1 prepare/export --direction forward|backward|left|right --cycles N。')
        print('仿真键盘界面：R5_2-1 view（仅运行既有程序，不编译）。实机：R5_2-1 hw run/back/left/right。')
        print('R5_2 prepare/export --cycles 1|2|4|6|8|12：纯文件准备，不编译、不访问电机。')
        print('R5 hw help：三套共用R5实测配置及服务；不自动联动吸盘。')
        return 0
    if args.action in ('prepare','export','gait','view'):
        if args.selector not in ('R5_1','R5_2','R5_2-1'):raise RuntimeError('请选择R5_1、R5_2或R5_2-1具体步态')
        if args.selector=='R5_1':
            if args.direction=='backward':raise RuntimeError('本R5_1包没有单腿后退规划')
            if args.action in ('prepare','export'):
                # Reuse the existing R5 maintenance guard before simulation/export.
                path=HERE.parents[1]/'controllers/r5/service.py'
                os.execv(sys.executable,[sys.executable,str(path),'--selector','R5_1','prepare-gaits',
                                        '--direction',args.direction,'--steps',str(args.steps or 4)])
            if args.action=='view':
                binary=HERE.parents[1]/'build/R5/r5_1_sim'
                if not binary.is_file():raise RuntimeError('缺少R5_1仿真程序；先在板端明确R5 hw build')
                return subprocess.call([str(binary),'--mode',args.direction,'--cycles',str(args.steps or 4)],cwd=HERE.parents[1])
        if args.action=='view':
            if args.selector=='R5_2':
                return subprocess.call([sys.executable,str(HERE/'R5_2/view.py')],cwd=HERE.parents[1])
            binary=HERE.parents[1]/'build/R5/r5_2_1_sim'
            if not binary.is_file():raise RuntimeError('缺少仿真程序，先在板端明确R5 hw build；不会自动编译')
            return subprocess.call([str(binary)],cwd=HERE.parents[1])
        import importlib.util
        spec=importlib.util.spec_from_file_location('r5_actions',HERE/args.selector/'adapter.py')
        api=importlib.util.module_from_spec(spec);spec.loader.exec_module(api)
        path=api.prepared(args.direction,(args.steps or 4) if args.selector=='R5_1' else (args.cycles or 2),generate=args.action in ('prepare','export'))
        print(str(path));return 0
    if args.action not in ('model', 'preview'):
        raise RuntimeError('未知R5入口；实机动作必须显式使用具体R5步态 hw；本指令未发送电机命令')
    result = inspect_model(args.torque)
    result['selected_namespace'] = args.selector
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        print('R5模型：'+str(error), file=sys.stderr)
        sys.exit(2)
