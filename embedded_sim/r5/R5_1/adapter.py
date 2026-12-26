# 功能与用途：核对R5_1原始模型和源码身份，准备有限次数的单足位置速度参考及缓存。
"""Finite R5 single-leg preparation; compilation and motor access are never implicit."""
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
VERSION = 'R5_1'
MODEL = ROOT/'embedded_sim/r5/models/climb_robot_r4_1_torque20.xml'
MODEL_SHA = 'e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321'
DIRECTIONS = ('forward', 'left', 'right')
COUNTS = (1, 4, 8)  # Common caches; --steps also accepts other finite counts.
DEFAULT_STEPS = 4
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')
ORDER = (0, 3, 1, 2)
NAMES = [f'{leg}_j{j}' for leg in LEGS for j in range(1, 5)]
HEADER = ['t_s', 'phase', 'swing_leg'] + [name+suffix for suffix in
          ('_q_cmd_rad', '_dq_cmd_rad_s', '_tau_ff_nm') for name in NAMES] + [leg+'_support' for leg in LEGS]
SOURCE_FILES = ('src/hardware_export.hpp', 'src/main.cpp', 'src/segmented_planner.hpp',
                'upstream/config/v0_r4.hpp', 'upstream/src/main.cpp')
PHASES = ('startup', 'settle', 'body_shift', 'body_settle', 'lift', 'travel', 'lower', 'touchdown', 'done')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def steps_value(steps):
    require(type(steps) is int and 1 <= steps <= 1000000, '--steps须为1～1000000次单腿摆动的整数；4次是一轮')
    return steps


def source_identity():
    source = json.loads((HERE/'UPSTREAM_SOURCE.json').read_text(encoding='utf-8'))
    for name, expected in source['files'].items():
        path = (HERE/'upstream'/name).resolve()
        require(path.is_relative_to((HERE/'upstream').resolve()) and sha(path) == expected,
                'R5_1上游文件身份不符：'+name)
    require(sha(MODEL) == MODEL_SHA == source['model_sha256'], 'R5_1需要当前R5 revision-4 XML')
    identities = ''.join(name+':'+sha(HERE/name)+'\n' for name in SOURCE_FILES)
    return hashlib.sha256(identities.encode()).hexdigest()


def context(direction, steps):
    require(direction in DIRECTIONS, 'R5_1支持forward/left/right；本包没有单腿后退规划')
    steps_value(steps)
    return dict(version=VERSION, direction=direction, steps=steps, step_unit='single_leg_swings',
                profile='v0_2_r4_1_model_aware_sole', model_sha256=MODEL_SHA,
                source_sha256=source_identity(), adapter_sha256=sha(Path(__file__)), rate_hz=100,
                hardware_yaw_feedback=False, hardware_gravity_feedforward=False, suction_integration=False)


def csv_details(path, steps):
    """Inspect actual exported samples, including the same low-speed gate contract as C++."""
    steps_value(steps)
    events, gates = [], []
    lifts = landings = count = 0
    previous = last = None
    with path.open(encoding='utf-8', newline='') as stream:
        require(stream.readline().strip() ==
                f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256={MODEL_SHA}',
                'R5_1 CSV模型/版本身份不符')
        reader = csv.DictReader(stream)
        require(reader.fieldnames == HEADER, 'R5_1 CSV须为标准55列')
        for row in reader:
            require(len(row) == 55 and None not in row and all(v is not None for v in row.values()), 'CSV行维数不符')
            stamp = float(row['t_s'])
            require(math.isfinite(stamp) and abs(stamp-count*.01) <= 1e-7, 'CSV必须从0开始逐样100 Hz')
            phase = row['phase']
            swing = float(row['swing_leg'])
            require(phase in PHASES and swing in (-1, 0, 1, 2, 3), '阶段或摆腿编号无效')
            swing = int(swing)
            values = [float(row[k]) for k in HEADER[3:]]
            require(all(map(math.isfinite, values)), 'CSV包含非有限数值')
            q, dq, tau, load = values[:16], values[16:32], values[32:48], values[48:]
            airborne = phase in ('lift', 'travel', 'lower', 'touchdown')
            require((swing >= 0) == airborne, '摆腿编号与阶段不一致')
            require(load == [0. if airborne and leg == swing else 1. for leg in range(4)], '单腿计划支撑掩码不符')
            require(not any(tau), '禁止将仿真PD/重力补偿输出导入实机前馈')
            require(max(map(abs, dq)) <= math.radians(100)+1e-7, '参考速度超过原规划100度/秒限幅')
            if not events or (phase, swing) != (events[-1]['phase'], events[-1]['swing_leg']):
                events.append(dict(phase=phase, swing_leg=swing, first_index=count, last_index=count,
                                   start_s=stamp, end_s=stamp, rows=0))
                if phase == 'lift':
                    require(swing == ORDER[lifts % 4], '单腿顺序须为左前→右后→右前→左后')
                    lifts += 1
                if phase == 'touchdown':
                    require(lifts == landings+1 and swing == ORDER[landings % 4], '落脚计数/腿位不匹配')
                    landings += 1
            events[-1].update(last_index=count, end_s=stamp, rows=events[-1]['rows']+1)
            if previous and any(load[l] < 1 and previous[2][l] == 1 for l in range(4)):
                require(previous[2] == [1.]*4 and max(map(abs, previous[1])) <= math.radians(1) and
                        max(abs(q[j]-previous[0][j]) for j in range(16)) <= math.radians(.1),
                        '抬腿前没有合法低速全支撑边界；未修改参考或删除承重门')
                gates.append(dict(after_index=count-1, source_time_s=stamp-.01, next_swing_leg=swing))
            previous, last = (q, dq, load), row
            count += 1
    require(count >= 2 and last['phase'] == 'done' and lifts == landings == steps,
            '导出未完成请求的单腿次数及末态保持')
    require(max(map(abs, previous[1])) <= math.radians(1) and previous[2] == [1.]*4,
            '末态须为低速四腿计划支撑')
    expected = ['startup', 'settle'] + list(('body_shift', 'body_settle', 'lift', 'travel', 'lower', 'touchdown') * steps) + ['done']
    require([e['phase'] for e in events] == expected and len(gates) == steps, '导出阶段顺序或抬腿边界数量不符')
    for event in events:
        event['sample_duration_s'] = round(event['rows']*.01, 8)
    return dict(rows=count, duration_s=float(last['t_s']), single_leg_swings=lifts,
                gait_order=[LEGS[l] for l in ORDER], phases=events, support_boundaries=gates,
                contact_source='planned_phase_not_measured', tau_feedforward='zero',
                hardware_validated=False, suction_integration=False)


def valid(path, identity):
    try:
        meta = json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        return (all(meta.get(k) == v for k, v in identity.items()) and meta.get('csv_sha256') == sha(path)
                and meta.get('phases') == csv_details(path, identity['steps'])['phases'])
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, csv.Error):
        return False


def prepared(direction='forward', steps=DEFAULT_STEPS, generate=False):
    identity = context(direction, steps)
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]
    path = ROOT/'runtime/R5_1/trajectories'/f'{direction}_steps_{steps}_{key}.csv'
    if valid(path, identity):
        return path
    require(generate, f'R5_1/{direction}的{steps}次单腿缓存未准备或身份不符；先在板端执行 '
            f'bash sim.sh R5_1 hw prepare-gaits --direction {direction} --steps {steps}；未发送运动请求')
    binary = ROOT/'build/R5/r5_1_sim'
    require(binary.is_file(), '缺少R5_1导出程序；先在板端明确执行 bash sim.sh R5 hw build')
    emitted = json.loads(subprocess.run([str(binary), '--export-identity'], capture_output=True,
                                      text=True, check=True, cwd=ROOT).stdout)
    require(all(emitted.get(k) == identity[k] for k in ('version', 'model_sha256', 'source_sha256', 'rate_hz')),
            'R5_1导出程序源码/模型身份过期；先在板端明确R5 hw build')
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='prepare_', dir=path.parent) as folder:
        output = Path(folder)/'gait.csv'
        subprocess.run([str(binary), '--headless', '--check-gait', '--mode', direction,
                        '--cycles', str(steps), '--hardware-trajectory', str(output)], check=True, cwd=ROOT)
        meta = dict(identity, **csv_details(output, steps), csv_sha256=sha(output))
        metadata = Path(folder)/'meta.json'
        metadata.write_text(json.dumps(meta, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        if path.exists() or Path(str(path)+'.manifest.json').exists():
            backup = path.parent/'cache_backups'/str(time.time_ns())
            backup.mkdir(parents=True)
            for old in (path, Path(str(path)+'.manifest.json')):
                if old.exists():
                    shutil.copy2(old, backup/old.name)
        output.replace(path)
        metadata.replace(Path(str(path)+'.manifest.json'))
    require(valid(path, identity), 'R5_1发布后校验失败；未发送运动请求')
    return path
