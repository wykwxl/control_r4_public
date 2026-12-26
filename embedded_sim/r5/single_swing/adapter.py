# 功能与用途：显式准备独立单足随摆推进的四腿70°参考，校验来源、五个等待点及原生只读契约。
"""Independent planning/cache adapter. No implicit build or motor/suction I/O."""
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
PROFILE = 'r5_single_swing'
REVISION = 1
MODEL = ROOT/'embedded_sim/r5/models/climb_robot_r4_1_torque20.xml'
MODEL_SHA = 'e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321'
SOURCE_FILES = ('src/hardware_export.hpp', 'src/main.cpp', 'src/segmented_planner.hpp', 'config/v0_r4.hpp',
                '../R5_1/upstream/config/v0_r4.hpp', '../R5_1/upstream/src/main.cpp')
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')
ORDER = (0, 3, 1, 2)
LIFT_DIRECTIONS = (1., -1., 1., -1.)
NAMES = [f'{leg}_j{joint}' for leg in LEGS for joint in range(1, 5)]
HEADER = ['t_s', 'phase', 'swing_leg'] + [name+suffix for suffix in
          ('_q_cmd_rad', '_dq_cmd_rad_s', '_tau_ff_nm') for name in NAMES] + [leg+'_support' for leg in LEGS]
MARKERS = ('R5_STAGE_READY', 'R5_STAGE_LANDED')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def steps_value(steps):
    require(type(steps) is int and steps == 4, '随摆推进仅支持四腿一轮，--steps须为4')
    return steps


def source_identity():
    provenance = json.loads((HERE/'SOURCE_PROVENANCE.json').read_text(encoding='utf-8'))
    require(provenance['model_sha256'] == MODEL_SHA == sha(MODEL), '随摆推进需要当前R5 revision-4 XML')
    for group in ('copied_files', 'readonly_dependencies'):
        for name, expected in provenance[group].items():
            require(name in SOURCE_FILES and sha(HERE/name) == expected, '随摆推进来源文件身份不符：'+name)
    require(set(provenance['copied_files']) | set(provenance['readonly_dependencies']) == set(SOURCE_FILES),
            '随摆推进来源清单不完整')
    identities = ''.join(name+':'+sha(HERE/name)+'\n' for name in SOURCE_FILES)
    return hashlib.sha256(identities.encode()).hexdigest()


def context(steps=4):
    steps_value(steps)
    return dict(version=VERSION, profile=PROFILE, direction='forward', steps=steps,
                segmented=True, step_unit='single_leg_swings', rate_hz=100,
                r5_single_swing_revision=REVISION, model_sha256=MODEL_SHA,
                source_sha256=source_identity(), adapter_sha256=sha(__file__),
                provenance_sha256=sha(HERE/'SOURCE_PROVENANCE.json'),
                lift_profile='lift70', lift_joint_target_deg=70., lift_joint_guarded_peak_deg=69.5,
                swing_clearance_m=.185, swing_cycle_s=3.25, max_reference_speed_deg_s=80.,
                all_support_body_advance=False, body_advance_during_swing=True,
                motor_parameter_profile='P003', swing_lift_kp=30., swing_kd=.4,
                motor_parameters=dict(stance_kp=[60.]*16, stance_kd=[1.2]*16,
                                      swing_kp=[30. if joint % 4 == 1 else 20. for joint in range(16)],
                                      swing_kd=[.4]*16, torque_budget_nm=[20.]*16, j10_trial='off'),
                hardware_yaw_feedback=False, hardware_gravity_feedforward=False)


def audit_details(line):
    require(line.startswith('SEGMENT_AUDIT '), '缺少随摆推进几何记录')
    data = dict(part.split('=', 1) for part in line.split()[1:])
    names = ('max_body_ik_residual_m', 'measured_support_drift_m', 'anchor_mutation_m',
             'hold_body_reference_drift', 'max_stationary_reference_rate_rad_s')
    result = {name: float(data[name]) for name in names}
    require(all(math.isfinite(value) and value >= 0 for value in result.values()), '随摆推进几何记录无效')
    require(result['anchor_mutation_m'] <= 1e-12 and result['hold_body_reference_drift'] <= 1e-12,
            '随摆推进保持参考或支撑锚点改变')
    require(result['max_stationary_reference_rate_rad_s'] <= math.radians(.11), '随摆推进等待段参考不静止')
    return result


def csv_details(path, steps=4):
    steps_value(steps)
    expected = [('startup', -1), ('settle', -1), ('R5_STAGE_READY', -1)]
    for leg in ORDER:
        expected.extend((phase, leg) for phase in ('lift', 'travel', 'lower', 'touchdown',
                                                 'R5_STAGE_LANDING_SETTLE', 'R5_STAGE_LANDED'))
    expected.append(('done', -1))
    events, rows, peaks = [], [], [0.]*4
    with Path(path).open(encoding='utf-8', newline='') as stream:
        require(stream.readline().strip() ==
                f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256={MODEL_SHA}',
                '随摆推进CSV模型或版本身份不符')
        reader = csv.DictReader(stream)
        require(reader.fieldnames == HEADER, '随摆推进CSV须为标准55列')
        for tick, row in enumerate(reader):
            require(len(row) == 55 and None not in row and all(value is not None for value in row.values()),
                    '随摆推进CSV行维数不符')
            stamp, leg, phase = float(row['t_s']), float(row['swing_leg']), row['phase']
            values = [float(row[key]) for key in HEADER[3:]]
            require(math.isfinite(stamp) and abs(stamp-tick*.01) < 1e-7 and all(map(math.isfinite, values)),
                    '随摆推进CSV时标或数值无效')
            require(leg in (-1, 0, 1, 2, 3), '随摆推进腿编号无效')
            leg = int(leg)
            q, dq, tau, load = values[:16], values[16:32], values[32:48], values[48:]
            swing = phase in ('lift', 'travel', 'lower', 'touchdown')
            require(load == [0. if swing and selected == leg else 1. for selected in range(4)] and
                    (not swing or leg >= 0), '随摆推进计划支撑状态不符')
            require(not any(tau) and max(map(abs, dq)) <= math.radians(80.)+1e-7,
                    '随摆推进禁止仿真前馈力矩或超过80°/s的参考速度')
            if swing:
                peaks[leg] = max(peaks[leg], LIFT_DIRECTIONS[leg]*math.degrees(q[4*leg+1]))
            if not events or (phase, leg) != (events[-1]['phase'], events[-1]['leg']):
                events.append(dict(phase=phase, leg=leg, first=tick, last=tick, start_s=stamp, end_s=stamp))
            else:
                events[-1].update(last=tick, end_s=stamp)
            rows.append((q, dq, load))
    require([(event['phase'], event['leg']) for event in events] == expected, '随摆推进阶段或固定腿序不符')
    require(all(68.99 <= peak <= 69.5+1e-6 for peak in peaks), '随摆推进第二关节未达到带方向的70°保护峰值')
    boundaries, landed = [], 0
    for event in events:
        phase, end = event['phase'], event['last']
        if phase == 'R5_STAGE_LANDED':
            landed += 1
        if phase not in MARKERS and phase != 'done':
            continue
        require(end-event['first'] >= 2, '随摆推进等待标记需要连续静止样本')
        a, b = rows[end-1], rows[end]
        require(max(map(abs, a[1]+b[1])) <= 1e-10 and
                max(abs(x-y) for x, y in zip(a[0], b[0])) <= 1e-10, '随摆推进等待端点不静止')
        require(all(rows[index][2] == [1.]*4 for index in range(event['first'], end+1)),
                '随摆推进等待点必须为四腿计划支撑')
        resume_step = resume_speed = 0.
        if end+1 < len(rows):
            resume_step = max(abs(x-y) for x, y in zip(b[0], rows[end+1][0]))
            resume_speed = max(map(abs, rows[end+1][1]))
            require(resume_step <= math.radians(.1) and resume_speed <= math.radians(1),
                    '随摆推进继续边界位置或速度不连续')
        if phase == 'R5_STAGE_LANDED' and landed == steps:
            continue
        kind = {'R5_STAGE_READY': 'ready_for_swing', 'R5_STAGE_LANDED': 'landed_before_swing',
                'done': 'complete'}[phase]
        boundaries.append(dict(after_index=end, time_s=event['end_s'], kind=kind, leg=event['leg'],
                               resume_step_deg=math.degrees(resume_step), resume_speed_deg_s=math.degrees(resume_speed)))
    require(len(boundaries) == 5, '随摆推进四腿参考必须有五个等待边界')
    return dict(rows=len(rows), duration_s=(len(rows)-1)*.01, phases=events, boundaries=boundaries,
                single_leg_swings=steps, lift_joint_peaks_deg=[peaks[leg] for leg in ORDER],
                lift_joint_peak_deg=dict(zip(LEGS, peaks)), suction_integration=False,
                sealed_feet_validated=False, contact_source='planned_not_measured',
                readiness_source='motor_feedback_only')


def details(path, steps=4):
    return csv_details(path, steps)


def valid(path, identity):
    try:
        meta = json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        if not all(meta.get(key) == value for key, value in identity.items()) or meta.get('csv_sha256') != sha(path):
            return False
        actual = csv_details(path, identity['steps'])
        return (all(meta.get(key) == value for key, value in actual.items()) and
                meta.get('geometry_details') == audit_details(meta.get('geometry_audit', '')) and
                meta.get('native_contract', {}).get('profile') == PROFILE and
                meta['native_contract'].get('r5_single_swing_revision') == REVISION and
                meta['native_contract'].get('boundaries') == [point['after_index'] for point in actual['boundaries']])
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, csv.Error):
        return False


def native_details(path):
    from controllers.r5.config_path import hardware_config
    binary = ROOT/'build/R5/r5ctl'
    require(binary.is_file(), '缺少R5原生程序，请先在维护窗口执行R5 hw build')
    result = subprocess.run([str(binary), 'single-swing-check', '--config', str(hardware_config(ROOT)),
                             '--gait', VERSION, '--steps', '4', '--trajectory', str(path)],
                            cwd=ROOT, capture_output=True, text=True)
    require(result.returncode == 0, '随摆推进原生只读检查失败：'+result.stderr.strip())
    value = json.loads(result.stdout)
    require(value.get('profile') == PROFILE and value.get('r5_single_swing_revision') == REVISION and
            value.get('parameter_profile') == 'P003' and value.get('model_family') == 'R5' and
            value.get('model_sha256') == MODEL_SHA and value.get('steps') == 4,
            'R5程序尚未支持当前随摆推进契约，请重新构建')
    details = csv_details(path)
    expected = [point['after_index'] for point in details['boundaries']]
    require(value.get('boundaries') == expected and value.get('rows') == details['rows'],
            '随摆推进Python/原生等待点或样本数不一致')
    return value


def prepared(steps=4, generate=False):
    identity = context(steps)
    if generate:
        from controllers.r5 import service
        service.require_preparation_idle()
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]
    path = ROOT/'runtime/R5_single_swing/stages'/f'forward_steps_4_{key}.csv'
    if valid(path, identity):
        return path
    require(generate, '随摆推进参考未准备或已过期；先执行 bash sim.sh combined prepare --swing-advance；未发送动作')
    binary = ROOT/'build/R5/r5_single_swing_sim'
    require(binary.is_file(), '缺少独立随摆推进规划器，请先在板端明确执行R5 hw build')
    emitted = json.loads(subprocess.run([str(binary), '--export-identity'], cwd=ROOT,
                                       check=True, capture_output=True, text=True).stdout)
    require(all(emitted.get(key) == identity[key] for key in ('version', 'model_sha256', 'source_sha256', 'rate_hz')),
            '随摆推进程序与当前独立源码身份不符，请重新构建')
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='prepare_', dir=path.parent) as folder:
        output = Path(folder)/'stages.csv'
        result = subprocess.run([str(binary), '--headless', '--check-gait', '--segmented', '--cycles', '4',
                                 '--hardware-trajectory', str(output)], cwd=ROOT, capture_output=True, text=True)
        transcript = result.stdout+'\n'+result.stderr
        evidence = path.parent/f'attempt_{time.time_ns()}.planner.txt'
        evidence.write_text(transcript, encoding='utf-8')
        require(result.returncode == 0, '随摆推进参考生成失败，未发布；记录：'+str(evidence))
        try:
            audits = [line for line in result.stdout.splitlines() if line.startswith('SEGMENT_AUDIT ')]
            require(len(audits) == 1, '随摆推进规划缺少唯一的几何审计记录')
            meta = dict(identity, **csv_details(output, steps), csv_sha256=sha(output), geometry_audit=audits[0],
                        geometry_details=audit_details(audits[0]), native_contract=native_details(output),
                        hardware_validated=False, compiled_reference_only=True)
        except (OSError, ValueError, TypeError, KeyError, RuntimeError, csv.Error) as error:
            failed = path.parent/'failed_exports'/str(time.time_ns())
            failed.mkdir(parents=True)
            if output.exists():
                shutil.copy2(output, failed/'stages.csv')
            shutil.copy2(evidence, failed/'planner.txt')
            (failed/'error.txt').write_text(str(error)+'\n', encoding='utf-8')
            raise RuntimeError(str(error)+'；未发布；失败记录：'+str(failed)) from error
        metadata = Path(folder)/'meta.json'
        metadata.write_text(json.dumps(meta, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        if path.exists() or Path(str(path)+'.manifest.json').exists():
            backup = path.parent/'cache_backups'/str(time.time_ns())
            backup.mkdir(parents=True)
            for previous in (path, Path(str(path)+'.manifest.json')):
                if previous.exists():
                    shutil.copy2(previous, backup/previous.name)
        output.replace(path)
        metadata.replace(Path(str(path)+'.manifest.json'))
        Path(str(path)+'.planner.txt').write_text(transcript, encoding='utf-8')
    require(valid(path, identity), '随摆推进参考发布后身份校验失败；未发送动作')
    return path
