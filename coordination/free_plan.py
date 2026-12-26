# 功能与用途：将键盘动作序列固化为独立的自由联合实机参考并验证缓存。
import csv
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import tempfile
import time

from controllers.r5 import service as motor
from embedded_sim.r5.free_planner import run as planner
from embedded_sim.r5.R5_1 import staged_adapter

from .board import motor_plan_limits
from .sequence import Plan, STAGED_LEG_ORDER, require


LEGS = ('FL', 'FR', 'RL', 'RR')
DIRECTIONS = {'w': 'forward', 's': 'backward', 'a': 'left', 'd': 'right'}
READY = 'R5_STAGE_FREE_READY'
LANDED = 'R5_STAGE_FREE_LANDED'
SWING = ('lift', 'travel', 'lower', 'touchdown')
REVISION = 1
CACHE = planner.ROOT/'runtime/R5_free/stages'
BASELINE_KEYS = ('1w', '2w', '3w', '4w', '4s', '1a', '3a', '1d', '2w4s')


@dataclass(frozen=True)
class Request:
    commands: tuple
    round_starts: tuple
    variant: str = None

    @property
    def translation(self):
        if self.variant and len(self.commands) in (2, 4) and self.commands[0] in ('forward', 'backward'):
            return self.commands[0]
        return None

    @property
    def ready_phase(self):
        if self.translation:
            return 'R5_STAGE_V3_W_READY' if self.translation == 'forward' else 'R5_STAGE_V3_S_READY'
        return 'R5_STAGE_V3_READY' if self.variant else READY

    @property
    def landed_phase(self):
        return 'R5_STAGE_V3_LANDED' if self.variant else LANDED

    @property
    def label(self):
        if not self.variant:
            return '原自由 10°'
        turn, speed = self.variant.split('-')
        return 'V3 '+turn+'° · '+('优化前进' if speed == 'optimized' else '标准')+' · 抬腿摆动Kp30'

    @property
    def order(self):
        result = []
        for leg in self.round_starts:
            index = STAGED_LEG_ORDER.index(leg)
            result.extend(STAGED_LEG_ORDER[index:]+STAGED_LEG_ORDER[:index])
        return tuple(result)


@dataclass(frozen=True)
class FreePlan(Plan):
    request: Request = None
    profile = 'r5_free'

    @property
    def order(self):
        return self.request.order

    @property
    def round_starts(self):
        return self.request.round_starts

    @property
    def steps(self):
        return len(self.round_starts)*4


def parse_keys(keys, variant=None, *, motor_cycles=1):
    pattern = ''.join(keys.lower().split())
    require(type(motor_cycles) is int and motor_cycles in (1, 2, 4) and
            (motor_cycles == 1 or (variant and pattern.endswith(('w', 's')))),
            '仅独立 V3 前后支持 2、4 周期')
    require(re.fullmatch(r'(?:[1-4]?[wasd])+', pattern) is not None,
            '输入WSAD指令，方向前可加首腿1～4，如2w4s1d')
    if variant is not None:
        require(isinstance(variant, str) and variant in planner.V3_KEYS, '未知V3档位')
        require(re.fullmatch(r'[1-4]?[wasd]', pattern), 'V3 每次只接受一条完整的方向指令')
        key = pattern[-1]
        number = pattern[:-1] or ('4' if key == 's' else '1')
        require(number+key in planner.V3_KEYS[variant], 'V3 方向、首腿或速度不在该档许可内')
        rounds = 90//int(variant.split('-')[0]) if key in 'ad' else motor_cycles
        return Request((DIRECTIONS[key],)*rounds, (int(number)-1,)*rounds, variant)
    commands, starts = [], []
    for number, key in re.findall(r'([1-4]?)([wasd])', pattern):
        direction = DIRECTIONS[key]
        default = 3 if key == 's' else 0
        leg = int(number)-1 if number else default
        require(LEGS[leg] in planner.ONLINE_SAFE_STARTS[direction],
                f'{key.upper()}首腿{LEGS[leg]}超出原规划方向许可')
        commands.append(direction)
        starts.append(leg)
        if key in ('a', 'd'):
            commands.extend([direction]*8)
            starts.extend([default]*8)
        require(len(starts) <= 64, '动作序列超过原规划的64个子轮')
    return Request(tuple(commands), tuple(starts))


def cache_key(identity):
    return hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]


def cache_identity(request):
    require(planner.digest(planner.MODEL) == planner.MODEL_SHA, '自由规划模型身份不符')
    identity = dict(revision=REVISION, model_sha256=planner.MODEL_SHA, source_sha256=planner.source_identity(),
                    adapter_sha256=planner.digest(Path(__file__)), rate_hz=100,
                    commands=list(request.commands), round_starts=list(request.round_starts))
    if request.variant:
        identity.update(free_v3_revision=1, variant=request.variant, speed_cap_deg_s=90,
                        servo_sha256=planner.source_identity(planner.SERVO_FILES))
    return CACHE/cache_key(identity), identity


def select_reference(request):
    """Keep published 10-degree inputs distinct from drafts made by today's planner."""
    current, identity = cache_identity(request)
    if request.variant:
        # Never reuse the old timing for the two corrected FR-first exports.
        revised = (request.variant in ('15-optimized', '30-optimized') and
                   request.commands == ('forward',)*4 and request.round_starts == (1,)*4)
        if not (current.exists() or current.is_symlink()):
            baseline = json.loads((planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']
            if all(identity[k] == baseline['reader'][k] for k in ('source_sha256', 'adapter_sha256', 'servo_sha256')):
                # The FR4 reader already contains both retimed exports. Only
                # earlier readers need the two exclusions. Preserve each
                # generator's actual source, adapter and servo identities.
                readers = ['previous_reader_b3', 'previous_reader_b2', 'previous_reader_stick016',
                           'previous_reader_20261218_fr4']
                if not revised:
                    readers.append('previous_reader_20261218_cycles')
                if not revised and not request.translation:
                    readers.append('previous_reader_20261217_v3')
                for reader in readers:
                    previous = dict(identity, **baseline[reader])
                    old = CACHE/cache_key(previous)
                    if old.exists() or old.is_symlink():
                        return old, previous, None
        return current, identity, None
    keys = next((k for k in BASELINE_KEYS if parse_keys(k) == request), None)
    if keys is None:
        return current, identity, None
    try:
        baseline = json.loads((planner.HERE/'SOURCE_PROVENANCE.json').read_bytes())['free_cache_baseline']
        require(set(baseline['entries']) == set(BASELINE_KEYS), '自由参考登记项不完整')
        record = baseline['entries'][keys]
        original = dict(identity, source_sha256=baseline['source_sha256'],
                        adapter_sha256=baseline['adapter_sha256'])
        folder = CACHE/cache_key(original)
        require(folder.name == record['folder'] and len(record['manifest_sha256']) == 64
                and len(record['csv_sha256']) == 64, f'{keys} 原参考登记与指令不符')
        reader = baseline['reader']
        compatible = (reader['source_sha256'] == identity['source_sha256'] and
                      reader['adapter_sha256'] == identity['adapter_sha256'])
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise RuntimeError('无法校验自由参考来源登记') from error
    # Neither a failed read nor a damaged current entry may select another version.
    if current.exists() or current.is_symlink() or not (folder.exists() or folder.is_symlink()):
        return current, identity, None
    require(compatible, f'{keys} 当前规划器或适配器未登记为原参考读取版本，请核对源码')
    return folder, original, record


def csv_details(path, request):
    ready, landed = request.ready_phase, request.landed_phase
    cap = 90 if request.variant else 80
    expected = [('startup',-1), ('settle',-1), (ready,-1)]
    for leg in request.order:
        expected.extend((phase, leg) for phase in (*SWING, 'R5_STAGE_LANDING_SETTLE', landed))
    expected.append(('done',-1))
    group, count, tick, stationary = -1, 0, -1, 0
    previous = None
    boundaries = []
    header = staged_adapter.base.HEADER

    def finish_group():
        phase, _ = expected[group]
        if phase in (ready, landed, 'done'):
            require(count >= 3 and stationary >= 2, f'{phase}缺少连续静止四支撑帧')
            if phase != landed or group != len(expected)-2:
                boundaries.append(tick)

    with path.open(encoding='utf-8', newline='') as stream:
        require(stream.readline().strip() == '# im6014_r4_trajectory version=R5_1 schema=1 rate_hz=100 model_sha256='+planner.MODEL_SHA,
                '自由参考模型或100Hz格式不符')
        reader = csv.reader(stream)
        require(next(reader, None) == list(header), '自由参考须为标准16轴55列')
        for row in reader:
            require(len(row) == 55, '自由参考列数异常')
            stamp, phase, leg = float(row[0]), row[1], int(row[2])
            angles = tuple(map(float, row[3:19]))
            speeds = tuple(map(float, row[19:35]))
            require(abs(stamp-(tick+1)*.01) < 1e-7 and all(map(math.isfinite, (*angles, *speeds))),
                    '自由参考时标或位置、速度无效')
            require(not any(map(float, row[35:51])) and max(map(abs, speeds)) <= math.radians(cap)+1e-7,
                    f'自由参考前馈须为零，速度须在{cap}°/s范围内')
            load = tuple(map(float, row[51:55]))
            require(load == tuple(0. if phase in SWING and leg==foot else 1. for foot in range(4)), '自由参考支撑标记异常')
            if group < 0 or expected[group] != (phase, leg):
                if group >= 0:
                    finish_group()
                    if expected[group][0] in (ready, landed):
                        require(max(abs(a-b) for a,b in zip(angles, previous)) <= math.radians(.1) and
                                max(map(abs, speeds)) <= math.radians(1), '落脚边界继续位置或速度不连续')
                group += 1
                require(group < len(expected) and expected[group] == (phase, leg), '自由参考动作阶段或腿序异常')
                count, stationary = 0, 0
            if previous is not None:
                require(max(abs((a-b)*100-v) for a,b,v in zip(angles,previous,speeds)) <= 1e-7,
                        '自由参考速度与100Hz角度增量不符')
            stationary = stationary+1 if max(map(abs, speeds)) <= 1e-10 else 0
            previous = angles
            count += 1
            tick += 1
    require(group == len(expected)-1, '自由参考没有完整执行所有子轮')
    finish_group()
    require(len(boundaries) == len(request.order)+1, '自由参考等待点数量异常')
    return dict(rows=tick+1, boundaries=boundaries)


def read_cache(folder, identity, request, record=None):
    path = folder/'reference.csv'
    manifest = folder/'manifest.json'
    require(not any(p.is_symlink() for p in (folder, path, manifest)), '自由参考不接受符号链接')
    raw = manifest.read_bytes()
    meta = json.loads(raw)
    if record is not None:
        require(hashlib.sha256(raw).hexdigest() == record['manifest_sha256'] and
                meta['csv_sha256'] == record['csv_sha256'], '原参考清单或轨迹与登记不符')
    require(meta['identity'] == identity and planner.digest(path) == meta['csv_sha256'], '自由参考缓存身份不符')
    details = meta['reference']
    boundaries = details['boundaries']
    require(len(boundaries) == len(request.order)+1 and all(type(i) is int for i in boundaries) and
            0 < boundaries[0] and all(a<b for a,b in zip(boundaries, boundaries[1:])) and
            boundaries[-1] == details['rows']-1, '自由参考缓存边界不符')
    require(staged_adapter.audit_details(meta['geometry_audit']) == meta['geometry'], '自由参考几何记录不符')
    return path, meta


def load_plan(request, *, baseline_only=False):
    folder, identity, record = select_reference(request)
    require(not baseline_only or record is not None, '当前选中的不是已登记的原版自由参考')
    try:
        path, meta = read_cache(folder, identity, request, record)
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, csv.Error) as error:
        if record is not None:
            raise RuntimeError(f'原参考 {folder.name} 校验失败，保留现场文件并核对备份：{error}') from error
        if request.translation:
            key = str(request.round_starts[0]+1) + ('w' if request.translation == 'forward' else 's')
            raise RuntimeError(f'多周期参考缺失或异常，请停机核对后执行 bash sim.sh motor-only prepare '
                               f'{request.variant} {key} --cycles {len(request.commands)}') from error
        raise RuntimeError(request.label+' 参考未准备或身份异常，请使用相同档位和按键执行 combined-free prepare') from error
    limits, config_sha = motor_plan_limits()
    ref = meta['reference']
    if request.variant:
        check_native(path, request, ref)
    return FreePlan(str(path), meta['csv_sha256'], tuple(ref['boundaries']), ref['rows'], *limits,
                    meta['geometry'], config_sha, request=request)


def prepare(request):
    motor.require_preparation_idle()
    require(motor.BINARY.is_file(), '请先在板端构建R5电机执行器')
    capabilities = subprocess.run([str(motor.BINARY), 'capabilities'], cwd=planner.ROOT,
                                  check=True, capture_output=True, text=True)
    require_motor(json.loads(capabilities.stdout), request, live=False)
    folder, identity, record = select_reference(request)
    if record is not None or folder != cache_identity(request)[0]:
        # A frozen input is read-only. Never publish new output in its directory.
        current, meta = read_cache(folder, identity, request, record)
        check_native(current, request, meta['reference'])
        return current
    try:
        current, meta = read_cache(folder, identity, request)
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, csv.Error):
        pass
    else:
        check_native(current, request, meta['reference'])
        return current
    binary = planner.require_binary()
    require(binary.get('free_reference_revision') == REVISION, '请先重新构建自由参考生成器')
    if request.variant:
        require(binary.get('free_v3_revision') == 1 and binary.get('servo_sha256') == identity['servo_sha256'],
                '请先构建匹配的 V3 参考生成器')
    CACHE.mkdir(parents=True, exist_ok=True)
    evidence = CACHE/f'{folder.name}_{time.time_ns()}.planner.txt'
    with tempfile.TemporaryDirectory(prefix='prepare_', dir=CACHE) as temp:
        draft = Path(temp)/'cache'
        draft.mkdir()
        path = draft/'reference.csv'
        command = [str(planner.BINARY), '--check-gait', '--turn-angle', '10',
                   '--command-script', ','.join(request.commands),
                   '--start-leg-script', ','.join(LEGS[leg] for leg in request.round_starts),
                   '--export-free-reference', str(path)]
        if request.variant:
            turn, speed = request.variant.split('-')
            key = next(k for k, direction in DIRECTIONS.items() if direction == request.commands[0])
            command = [str(planner.BINARY), '--check-gait', '--turn-profile', turn, '--speed', speed,
                       '--keys', key.upper(), '--start-leg', LEGS[request.round_starts[0]],
                       '--export-v3-reference', str(path)]
            if request.translation:
                command += ['--motor-cycles', str(len(request.commands))]
        with evidence.open('x', encoding='utf-8') as transcript:
            result = subprocess.run(command, cwd=planner.ROOT, stdout=transcript, stderr=subprocess.STDOUT)
        require(result.returncode == 0, f'自由参考生成失败，记录 {evidence}')
        audits = [line for line in evidence.read_text(encoding='utf-8').splitlines() if line.startswith('SEGMENT_AUDIT ')]
        require(len(audits) == 1, '本次生成缺少唯一的分段几何记录')
        details = csv_details(path, request)
        check_native(path, request, details)
        meta = dict(identity=identity, csv_sha256=planner.digest(path), reference=details,
                    geometry_audit=audits[0], geometry=staged_adapter.audit_details(audits[0]), evidence=str(evidence))
        (draft/'manifest.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        if folder.exists():
            folder.rename(CACHE/f'{folder.name}.previous-{time.time_ns()}')
        draft.rename(folder)
    return read_cache(folder, identity, request)[0]


def check_native(path, request, details):
    command = [str(motor.BINARY), 'free-v3-check' if request.variant else 'free-check', '--config', str(motor.CONFIG), '--gait', 'R5_1',
               '--trajectory', str(path), '--round-starts', ''.join(map(str, request.round_starts))]
    if request.translation:
        command += ['--motor-direction', request.translation]
    result = subprocess.run(command, cwd=planner.ROOT, capture_output=True, text=True)
    require(result.returncode == 0, 'R5只读分段校验失败：'+result.stderr.strip())
    require(json.loads(result.stdout) == details, 'R5执行器与参考生成器的等待点不一致')


def require_motor(motor_state, request=None, *, live=True):
    if request and request.variant:
        require(motor_state.get('free_v3_revision') == 1, 'R5 执行器缺少 V3 接口，请构建并加载新版本')
        if request.translation:
            require(motor_state.get('motor_cycles_revision') == 1, '请先构建支持独立多周期的 R5 执行器')
        if live:
            require(motor_state.get('free_v3_config_ready') is True, 'V3 需要兼容的PD、力矩预算、补偿和支撑门，关闭J10试验')
    require(motor_state.get('free_stage_revision') == REVISION,
            '板端R5后台尚未加载自由联合接口，请构建并按现场流程重启R5')
