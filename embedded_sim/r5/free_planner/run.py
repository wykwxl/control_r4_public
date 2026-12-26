#!/usr/bin/env python3
"""Explicit Linux simulation entry; no motor, suction or production-adapter imports."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import tempfile
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BUILD = ROOT/'build/R5_free'
BINARY = BUILD/'r5_1_free_sim'
MODEL = HERE.parent/'models/climb_robot_r4_1_torque20.xml'
MODEL_SHA = 'e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321'
SOURCE_FILES = ('src/main.cpp', 'src/segmented_planner.hpp',
                'src/free_reference.hpp', 'config/v0_r4.hpp', 'src/swing_clock.hpp')
SERVO_FILES = ('src/servo_sim.hpp', 'src/servo_viewer.hpp', 'src/deployment_replay.hpp',
               '../../../controllers/r4/control.hpp', '../../../controllers/r4/support.hpp',
               '../../../controllers/r4/transport.hpp', '../../../controllers/r4/include/im6014.hpp')
ONLINE_SAFE_STARTS = {
    'forward': {'FL', 'FR', 'RL', 'RR'},
    'backward': {'RR'},
    'left': {'FL', 'RL', 'RR'},
    'right': {'FL', 'RR'},
}


# One WSAD action per V3 joint motor/suction task. The speed tier applies to W only.
V3_KEYS = {
    '15-standard': ('1w','2w','3w','4w','4s','1a','3a','1d'),
    '30-standard': ('1w','2w','3w','4w','4s','1a','1d'),
    '15-optimized': ('1w','2w','3w','4w'),
    '30-optimized': ('1w','2w','3w','4w'),
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_identity(files=SOURCE_FILES):
    identities = ''.join(f'{name}:{digest(HERE/name)}\n' for name in files)
    return hashlib.sha256(identities.encode('utf-8')).hexdigest()


def online_request(commands, requested_leg):
    sequence = [item.strip().lower() for item in commands.split(',')]
    if not 1 <= len(sequence) <= 64 or any(item not in ONLINE_SAFE_STARTS for item in sequence):
        raise RuntimeError('--commands须为1～64个forward/backward/left/right子轮')
    if requested_leg != 'auto':
        allowed = set.intersection(*(ONLINE_SAFE_STARTS[item] for item in sequence))
        if requested_leg not in allowed:
            raise RuntimeError('所选首腿不满足方向许可；允许：'+','.join(sorted(allowed)))
    return sequence, requested_leg


def checked_build_directory():
    if (ROOT/'build').is_symlink() or BUILD.is_symlink() or not BUILD.resolve().is_relative_to(ROOT):
        raise RuntimeError('自由规划构建目录必须位于当前项目，且不能为符号链接')
    cache = BUILD/'CMakeCache.txt'
    if cache.is_file():
        home = next((line.split('=', 1)[1] for line in cache.read_text().splitlines()
                     if line.startswith('CMAKE_HOME_DIRECTORY:INTERNAL=')), None)
        if home is None or Path(home).resolve() != HERE:
            raise RuntimeError('build/R5_free属于其他源码目录；保留该目录并另行核对，不自动覆盖或移动')
    return BUILD


def require_binary():
    checked_build_directory()
    if not BINARY.is_file():
        raise RuntimeError('缺少自由规划仿真程序，请在原生 Linux 副本执行 bash r5_sim.sh build')
    result = subprocess.run([str(BINARY), '--export-identity'], cwd=ROOT,
                            check=True, capture_output=True, text=True)
    identity = json.loads(result.stdout)
    expected = dict(version='R5_1_free', scope='simulation_only', hardware_export=False,
                    model_sha256=MODEL_SHA, source_sha256=source_identity())
    if any(identity.get(key) != value for key, value in expected.items()):
        raise RuntimeError('自由规划程序与当前源码不符，请在原生 Linux 副本执行 bash r5_sim.sh build')
    return identity


def build():
    destination = checked_build_directory()
    jobs = int(os.environ.get('IM6014_JOBS', '4'))
    if not 1 <= jobs <= 64:
        raise RuntimeError('IM6014_JOBS须为1～64')
    subprocess.run(['cmake', '-S', str(HERE), '-B', str(destination),
                    '-DCMAKE_BUILD_TYPE=Release', '-DBUILD_TESTING=ON'], check=True, cwd=ROOT)
    subprocess.run(['cmake', '--build', str(destination), '--target',
                    'r5_1_free_sim', 'r5_1_free_online_segment_test',
                    'r5_free_swing_clock_test', '--parallel', str(jobs)],
                   check=True, cwd=ROOT)
    receipt = dict(require_binary(), platform=platform.machine(), hardware_access=False)
    if receipt.get('servo_sha256') != source_identity(SERVO_FILES):
        raise RuntimeError('Servo 模块与当前源码不一致，未更新构建回执')
    (destination/'build_receipt.json').write_text(json.dumps(receipt, indent=2)+'\n', encoding='utf-8')
    print('自由规划仿真已构建；现有build/R5和控制服务未改。')
    return 0


def compare_cache():
    # Regenerate in temporary storage only. Never publish a manifest for an
    # old CSV under a new source identity, even if all comparisons pass.
    baseline = json.loads((HERE/'SOURCE_PROVENANCE.json').read_text(encoding='utf-8'))['free_cache_baseline']
    cache = ROOT/'runtime/R5_free/stages'
    if len(baseline['entries']) != 9:
        raise RuntimeError('九组基准缓存登记不完整')
    changed = []
    for key, row in baseline['entries'].items():
        if len(row['folder']) != 20 or any(c not in '0123456789abcdef' for c in row['folder']):
            raise RuntimeError('原缓存路径不符合 20 位哈希格式')
        folder = cache/row['folder']
        raw = (folder/'manifest.json').read_bytes()
        if hashlib.sha256(raw).hexdigest() != row['manifest_sha256']:
            raise RuntimeError(f'{key} 原参考清单与登记不符')
        manifest = json.loads(raw)
        identity = manifest['identity']
        expected = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]
        if (expected != folder.name or identity['model_sha256'] != MODEL_SHA or
                identity['source_sha256'] != baseline['source_sha256'] or
                identity['adapter_sha256'] != baseline['adapter_sha256'] or
                manifest['csv_sha256'] != row['csv_sha256'] or
                digest(folder/'reference.csv') != row['csv_sha256']):
            raise RuntimeError(f'{key} 原缓存或清单与迁移基准不符')
        legs = [('FL', 'FR', 'RL', 'RR')[i] for i in identity['round_starts']]
        print(f'{key} 重新生成临时参考…', flush=True)
        with tempfile.TemporaryDirectory(prefix='r5_compare_') as directory:
            draft = Path(directory)/'reference.csv'
            command = [str(BINARY), '--check-gait', '--turn-angle', '10',
                       '--command-script', ','.join(identity['commands']),
                       '--start-leg-script', ','.join(legs), '--export-free-reference', str(draft)]
            result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
            if result.returncode or not draft.is_file():
                raise RuntimeError(f'{key} 原参考导出失败 '+(result.stdout+result.stderr)[-1600:])
            actual = digest(draft)
        if actual != row['csv_sha256']:
            changed.append(key)
            print(f'{key} 不一致 old={row["csv_sha256"]} new={actual}')
        else:
            print(f'{key} 字节一致 {actual}')
    if changed:
        raise RuntimeError('停止迁移，需检查轨迹差异 '+', '.join(changed))
    print(f'全部 {len(baseline["entries"])} 组旧参考逐字节一致，未发布或替换缓存')
    return 0


def servo_entry(arguments):
    parser = argparse.ArgumentParser(
        prog='bash r5_sim.sh', allow_abbrev=False,
        usage='%(prog)s [15|30] [online|plan|replay|check|build|test|compare-cache] [WASDZC] [--speed standard|optimized]',
        description='R5 离线仿真，默认每轮 15°、标准前进。首次用 build 显式构建，不访问实机。')
    profile = arguments.pop(0) if arguments and arguments[0] in ('15', '30') else '15'
    parser.add_argument('action', nargs='?', default='online',
                        choices=('online', 'plan', 'replay', 'check', 'build', 'test', 'compare-cache'))
    parser.add_argument('keys', nargs='?', help='plan / replay 按键串，默认 W')
    parser.add_argument('--speed', choices=('standard', 'optimized'), help='仅改变前进节拍与步长')
    parser.add_argument('--start-leg', choices=('FL', 'FR', 'RL', 'RR'))
    args = parser.parse_intermixed_args(arguments)
    if args.keys is not None and args.action not in ('plan', 'replay'):
        parser.error('仅 plan 或 replay 接收按键串')
    keys = 'W' if args.keys is None else args.keys.upper()
    if not keys or any(key not in 'WASDZC' for key in keys):
        parser.error('按键串只能包含 WASDZC')
    rounds = {'A': 90//int(profile), 'D': 90//int(profile), 'Z': 30//int(profile), 'C': 30//int(profile)}
    if sum(rounds.get(key, 1) for key in keys) > 64:
        parser.error('按键串最多展开为 64 轮')
    if profile == '30' and any(a in 'DC' and b in 'AZ' for a, b in zip(keys, keys[1:])):
        parser.error('30° 档拒绝右转直接接左转')
    if args.action in ('build', 'test', 'compare-cache') and (args.speed or args.start_leg):
        parser.error('构建、测试与原缓存对照不接收运动参数')
    if args.action == 'check' and args.start_leg:
        parser.error('check 固定使用默认首腿')
    if profile == '30' and keys[0] in 'ADZC' and args.start_leg not in (None, 'FL'):
        parser.error('30° 转向要求左前起步')
    if args.action == 'online' and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise RuntimeError('窗口需要 Linux 图形桌面，普通终端可选 replay W')
    if args.action == 'build':
        return build()
    identity = require_binary()
    if identity.get('servo_sha256') != source_identity(SERVO_FILES):
        raise RuntimeError('Servo 仿真与源码不符，先执行 bash r5_sim.sh build')
    if args.action == 'compare-cache':
        return compare_cache()
    if args.action == 'test':
        return subprocess.call(['ctest', '--test-dir', str(BUILD), '-R', '^r5_free_',
                                '--no-tests=error', '--output-on-failure'], cwd=ROOT)
    flags = ['--turn-profile', profile, '--speed', args.speed or 'standard']
    if args.start_leg:
        flags += ['--start-leg', args.start_leg]
    if args.action == 'check':
        for params in (['--check-model'], ['--check-static']):
            subprocess.run([str(BINARY), *params], cwd=ROOT, check=True)
        return subprocess.call([str(BUILD/'r5_1_free_online_segment_test'), '--live-hold',
                                profile, args.speed or 'standard'], cwd=ROOT)
    if args.action == 'online':
        params = ['--online-stdin']
    else:
        params = ['--replay' if args.action == 'replay' else '--check-gait', '--keys', keys]
    return subprocess.call([str(BINARY), *params, *flags], cwd=ROOT)


def main(arguments=None):
    arguments = list(sys.argv[1:] if arguments is None else arguments)
    if platform.system() != 'Linux' or 'microsoft' in platform.release().lower():
        raise RuntimeError('仅支持原生 Linux 仿真环境')
    if digest(MODEL) != MODEL_SHA:
        raise RuntimeError('自由规划模型身份不符，不加载其他模型')
    if arguments[:1] == ['servo']:
        return servo_entry(arguments[1:])
    parser = argparse.ArgumentParser(description='独立自由首腿仿真；不连接硬件、不生成实机CSV')
    parser.add_argument('action', choices=('online-build', 'online', 'online-check', 'online-test', 'online-info'))
    parser.add_argument('--commands', help='online-check子轮序列；其中left/right各为10°，不是键盘90°宏')
    parser.add_argument('--start-leg', choices=('auto', 'FL', 'FR', 'RL', 'RR'), default='auto')
    parser.add_argument('--long-turns', action='store_true', help='online-test额外运行完整左右90°长测试')
    args = parser.parse_args(arguments)
    if args.commands is not None and args.action != 'online-check':
        raise RuntimeError('--commands仅用于online-check；交互online由操作者逐条输入')
    if args.start_leg != 'auto' and args.action not in ('online', 'online-check'):
        raise RuntimeError('--start-leg仅用于online或online-check')
    if args.long_turns and args.action != 'online-test':
        raise RuntimeError('--long-turns仅用于online-test')
    if args.action == 'online-info':
        print(json.dumps(dict(scope='simulation_only', model_sha256=MODEL_SHA,
                              source_sha256=source_identity(), binary=str(BINARY),
                              hardware_export=False), indent=2))
        return 0
    if args.action == 'online-build':
        return build()
    if args.action == 'online':
        if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            raise RuntimeError('online需要板端图形桌面或X11显示转发；普通SSH终端使用online-check')
        require_binary()
        command = [str(BINARY), '--online-stdin']
        if args.start_leg != 'auto':
            command += ['--start-leg', args.start_leg]
        print('W/S前后各四腿一轮；A/D目标左右90°；1/2/3/4选择下一指令首腿FL/FR/RL/RR；Q在整轮边界停止。', flush=True)
        print('仅普通地面仿真：吸盘约束关闭，不访问电机或泵阀。', flush=True)
        return subprocess.call(command, cwd=ROOT)
    if args.action == 'online-check':
        sequence, leg = online_request('forward' if args.commands is None else args.commands, args.start_leg)
        require_binary()
        command = [str(BINARY), '--command-script', ','.join(sequence),
                   '--turn-angle', '10', '--headless', '--check-gait']
        if leg != 'auto':
            command += ['--start-leg', leg]
        print('离线仿真子轮检查；left/right各10°；不访问硬件。', flush=True)
        return subprocess.call(command, cwd=ROOT)
    require_binary()
    command = ['ctest', '--test-dir', str(BUILD), '--output-on-failure']
    command += ['-LE', 'servo_long' if args.long_turns else 'long_turn|servo_long']
    return subprocess.call(command, cwd=ROOT)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        print('自由规划仿真：'+str(error), file=sys.stderr)
        sys.exit(2)
