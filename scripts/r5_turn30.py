#!/usr/bin/env python3
"""One-cycle diagonal turn demo. No suction commands or automatic continuation."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from controllers.r5 import service as api

SHA = {
    'left': '57b5e5f6250191a6058b1cc2951a13743cd9c5903b836802a483e38351e7bda0',
    'right': 'fb9a5c0b743312e93ec35287151a0fb0fc6d1b1ab65c226a6b0037bcd55d2407',
}
GROUPS = {'left': 'BA', 'right': 'AB'}


def reference(direction):
    path = ROOT / 'trajectories' / 'R5_turn30_v2' / (direction + '.csv')
    if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest() != SHA[direction]:
        raise RuntimeError('30° 轨迹身份不符，请核对交付文件')
    return path


def check():
    api.require_preparation_idle()
    api.require_binary(require_startup_guard=True)
    if not api.CONFIG.is_file() or api.CONFIG.is_symlink() or api.CONFIG.parent.is_symlink():
        raise RuntimeError('请核对现场 R5 标定文件，未创建或覆盖配置')
    common = ['--config', str(api.CONFIG), '--gait', 'R5_2-1']
    subprocess.run([str(api.BINARY), 'validate', *common], cwd=ROOT, check=True,
                   stdout=subprocess.DEVNULL)
    for direction in GROUPS:
        subprocess.run([str(api.BINARY), 'turn30-v2-check-' + direction, *common,
                        '--trajectory', str(reference(direction))], cwd=ROOT, check=True)
    print('V2 双向参考和现场 P002 参数检查通过。未打开串口。')


def status():
    s = api.status()
    api.require_family(s)
    api.require_fault_policy(s)
    if s.get('turn30_revision') != 2 or s.get('motor_estop_revision', 0) < 1:
        raise RuntimeError('当前后台不支持 turn30 或缺少软急停，请在维护窗口确认构建与服务版本')
    return s


def show(s):
    print('V2 状态', s['state'], 'P002 匹配', s.get('turn30_p002_match'),
          '任务', s.get('stage_profile'), '方向', s.get('biped_timing'),
          'FOC', s.get('foc_ready'), '已回零', s.get('home_verified'), '已发帧', s.get('source_samples_sent'),
          '已完成组数', s.get('completed_groups'), '下一组', s.get('stage_next_group') or '—',
          '允许继续', s.get('stage_ready'), '许可剩余秒', round(s.get('turn30_remaining_s', 0), 2),
          '错误', s.get('request_error') or '无', flush=True)


def main():
    parser = argparse.ArgumentParser(description='R5 V2 单轮 30° 双足展示，仅限独立承托、足端脱附、泵阀 OFF')
    sub = parser.add_subparsers(dest='action', required=True)
    sub.add_parser('check', help='后台停止时只读检查两套参考及现场配置')
    sub.add_parser('status').add_argument('--json', action='store_true')
    sub.add_parser('watch')
    sub.add_parser('hold', help='取消本轮并保持，不能继续')
    for action in ('start', 'next'):
        cmd = sub.add_parser(action, allow_abbrev=False)
        cmd.add_argument('direction', choices=tuple(GROUPS))
        if action == 'next':
            cmd.add_argument('group', choices=('A', 'B'))
        cmd.add_argument('--supported-test', action='store_true', required=True,
                         help='已确认独立承托、足端脱附和泵阀 OFF')
    args = parser.parse_args()
    if args.action == 'check':
        check()
        return
    s = status()
    if args.action == 'status':
        if args.json:
            print(json.dumps(s, ensure_ascii=False, indent=2))
        else:
            show(s)
        return
    if args.action == 'watch':
        while True:
            show(s)
            time.sleep(.5)
            s = status()
    if args.action == 'hold':
        if s.get('stage_profile') != 'r5_turn30_v2' or not s.get('stage_active'):
            raise RuntimeError('当前没有可取消的 V2 转弯任务，请核对后台状态')
        print(api.call('hold'))
        return
    if s.get('turn30_p002_match') is not True:
        raise RuntimeError('当前后台参数与 V2 仿真 P002 不一致，请核对配置，不要改写现场标定')
    if s.get('fault_hold') or s.get('request_error') or not s.get('foc_confirmed') or s.get('foc_ready') != 16:
        raise RuntimeError('后台故障、请求异常或 16 轴未全部就绪，请核对 status')
    direction = args.direction
    if args.action == 'start':
        if s.get('stage_active') or s['state'] != 'WAIT' or not s.get('home_verified') or not s.get('ready'):
            raise RuntimeError('请先完成回零并确认 WAIT，无其他活动任务')
        cmd = f'turn30-v2-start {direction} {reference(direction)}'
    else:
        timing = 'turn30_' + direction
        n = s.get('completed_groups')
        if (s.get('stage_profile') != 'r5_turn30_v2' or s.get('biped_timing') != timing or
                not s.get('stage_active') or not s.get('stage_ready') or s['state'] != 'STAGE_WAIT' or
                s.get('turn30_remaining_s', 0) <= 0 or n not in (0, 1) or
                args.group != GROUPS[direction][n] or s.get('stage_next_group') != args.group):
            raise RuntimeError('方向、待摆组或停稳条件不符，请核对 turn30-v2 status')
        cmd = (f"turn30-v2-next {timing} {args.group} {s['stage_session']} "
               f"{s['stage_run']} {s['stage_gate']}")
    print(api.call(cmd), flush=True)
    print('请求已接收。请用 turn30-v2 status 核对停稳或完成状态。')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit('退出客户端，后台状态不变')
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.SubprocessError) as exc:
        sys.exit('turn30 失败，请核对状态，勿自动重发。' + str(exc))
