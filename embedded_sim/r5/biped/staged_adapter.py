# 功能与用途：核对双足模型与规划身份，准备独立A/B组分段缓存和合法等待边界。
"""Prepare angle-specific diagonal stages from the frozen R5 planner."""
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
UPSTREAM = HERE.parent/'R5_2-1/upstream'
MODEL_SHA = 'e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321'
VERSION = 'R5_2-1'
PROFILE = 'R5_BIPED_FORWARD'
REVISION = 1
COUNTS = (2, 4, 8)
HOME, HALF = 300, 350
DEFAULT_LIFT_DEG = 35
LIFT_ANGLES = (DEFAULT_LIFT_DEG, 60)
DEFAULT_SWING_DEG = 40
SWING_ANGLES = (DEFAULT_SWING_DEG, 25)
SUPPORT_DEG = 3
APEX_SAMPLE = 167  # Nearest 100 Hz sample to the frozen 77/46 s J2 apex.
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')
NAMES = [f'{leg}_j{joint}' for leg in LEGS for joint in range(1, 5)]
HEADER = ['t_s', 'phase', 'swing_leg'] + [name+suffix for suffix in
          ('_q_cmd_rad', '_dq_cmd_rad_s', '_tau_ff_nm') for name in NAMES] + [leg+'_support' for leg in LEGS]
GROUPS = {'A': {'legs': [0, 3], 'cups': [4, 8]}, 'B': {'legs': [1, 2], 'cups': [12, 16]}}
PLANNER_FILES = ('LICENSE', 'NOTICE', 'include/r4_position/trajectory.hpp', 'src/trajectory.cpp',
                 'src/frozen/angle_v1/config.hpp', 'src/frozen/angle_v1/quintic.hpp',
                 'src/frozen/angle_v18/plan.hpp', 'src/frozen/backward_plan.hpp',
                 'src/frozen/coordinated_curve.hpp', 'src/frozen/frozen_tables.hpp',
                 'src/frozen/r4_admission.hpp', 'src/frozen/study_plan.hpp', 'src/frozen/v2_design.hpp')


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def cycles_value(cycles):
    require(type(cycles) is int and cycles in COUNTS, '双足周期数仅支持2、4、8')
    return cycles


def lift_value(lift_deg):
    require(type(lift_deg) is int and lift_deg in LIFT_ANGLES, '双足J2参考幅值仅支持35°或60°')
    return lift_deg


def swing_value(swing_deg):
    require(type(swing_deg) is int and swing_deg in SWING_ANGLES, '双足J1摆动幅值仅支持25°或40°')
    return swing_deg


def reference_angles(lift_deg=None, swing_deg=None):
    lift = lift_value(DEFAULT_LIFT_DEG if lift_deg is None else lift_deg)
    swing = swing_value(DEFAULT_SWING_DEG if swing_deg is None else swing_deg)
    require(swing != 25 or lift == 60, '双足J1 25°试验档需要同时指定 --lift-angle-deg 60')
    return lift, swing


def load_profile():
    values = json.loads((HERE/'profile.json').read_text(encoding='utf-8'))
    expected = dict(schema=1, profile=PROFILE, sample_hz=100, home_frames=HOME, half_frames=HALF,
                    default_cycles=2, allowed_cycles=list(COUNTS), groups=GROUPS,
                    reference_speed_limit_deg_s=100, j1_swing_deg=DEFAULT_SWING_DEG, j1_support_deg=SUPPORT_DEG,
                    j2_lift_deg=DEFAULT_LIFT_DEG, j3_ratio=-.9, j4_hold_home=True,
                    motor_config='runtime/R5/hardware.conf', suction_integration=False)
    require(json.dumps(values, sort_keys=True) == json.dumps(expected, sort_keys=True),
            '双足配置与已冻结的源步态不符；未修改参考或运动参数')
    return values


def source_identity():
    manifest = json.loads((UPSTREAM/'SHA256SUMS.json').read_text(encoding='utf-8'))
    paths = {'planner/'+name: UPSTREAM/name for name in PLANNER_FILES}
    for name in PLANNER_FILES:
        require(manifest.get(name) == sha(UPSTREAM/name), '双足原规划文件身份不符：'+name)
    require(sha(ROOT/'embedded_sim/r5/models/climb_robot_r4_1_torque20.xml') == MODEL_SHA, '双足R5模型身份不符')
    paths['src/export.cpp'] = HERE/'src/export.cpp'
    payload = ''.join(name+':'+sha(paths[name])+'\n' for name in sorted(paths))
    return hashlib.sha256(payload.encode()).hexdigest()


def context(cycles, *, lift_deg=None, swing_deg=None):
    cycles_value(cycles)
    lift, swing = reference_angles(lift_deg, swing_deg)
    load_profile()
    return dict(version=VERSION, profile=PROFILE, cycles=cycles, stage_revision=REVISION, sample_hz=100,
                j2_lift_deg=lift, j1_swing_deg=swing,
                model_sha256=MODEL_SHA, source_sha256=source_identity(),
                adapter_sha256=sha(Path(__file__)), profile_sha256=sha(HERE/'profile.json'))


def phase_at(index):
    if index < HOME:
        return 'R5_BIPED_HOME_REFERENCE'
    group = ('A', 'B')[((index-HOME)//HALF) % 2]
    other = 'B' if group == 'A' else 'A'
    local = (index-HOME) % HALF
    phase = (group+'_LIFT' if local < 103 else group+'_ADVANCE_AND_'+other+'_SUPPORT_PUSH' if local < 168
             else group+'_LOWER' if local < 335 else 'A_CONTACT_HOLD' if group == 'A' else 'FINAL_HOLD')
    return 'R5_BIPED_'+phase


def support_at(index):
    if index < HOME or (index-HOME) % HALF >= 335:
        return [1.] * 4
    return [0., 1., 1., 0.] if ((index-HOME)//HALF) % 2 == 0 else [1., 0., 0., 1.]


def csv_details(path, cycles, *, lift_deg=None, swing_deg=None):
    cycles_value(cycles)
    if lift_deg is not None:
        lift_value(lift_deg)
    if swing_deg is not None:
        swing_value(swing_deg)
    boundaries, previous, count = [], None, 0
    expected_rows = HOME+2*HALF*cycles
    with Path(path).open(encoding='utf-8', newline='') as stream:
        require(stream.readline().strip() ==
                f'# im6014_r4_trajectory version={VERSION} schema=1 rate_hz=100 model_sha256={MODEL_SHA}',
                '双足CSV模型/版本身份不符')
        reader = csv.DictReader(stream)
        require(reader.fieldnames == HEADER, '双足CSV须使用现有55列协议')
        for index, row in enumerate(reader):
            require(index < expected_rows and len(row) == 55 and None not in row and
                    all(value is not None for value in row.values()), '双足CSV行数或维度异常')
            stamp, leg = float(row['t_s']), float(row['swing_leg'])
            values = [float(row[name]) for name in HEADER[3:]]
            require(math.isfinite(stamp) and abs(stamp-index*.01) <= 1e-7 and
                    leg == -1 and row['phase'] == phase_at(index) and all(map(math.isfinite, values)),
                    '双足CSV时标、组别、相位或数值异常')
            q, dq, tau, load = values[:16], values[16:32], values[32:48], values[48:]
            require(load == support_at(index) and not any(tau) and
                    max(map(abs, dq)) <= math.radians(100)+1e-7, '双足支撑权重/速度/零前馈契约异常')
            require(all(abs(angle) <= math.radians(70 if j % 4 == 1 else 90)+1e-10 for j, angle in enumerate(q)),
                    '双足原规划位置范围异常')
            require(all(q[j] == 0 and dq[j] == 0 for j in (3, 7, 11, 15)) and
                    all(abs(q[j]+.9*q[j-2]) <= 1e-9 and abs(dq[j]+.9*dq[j-2]) <= 1e-9 for j in (2, 6, 10, 14)),
                    '双足J4保持或J1/J3耦合异常')
            require(index >= HOME or not any(q+dq), '双足HOME参考必须为零')
            if lift_deg is not None and index >= HOME and (index-HOME) % HALF == APEX_SAMPLE:
                group = ('A', 'B')[((index-HOME)//HALF) % 2]
                for leg, sign in enumerate((1, -1, 1, -1)):
                    target = math.radians(sign*lift_deg) if leg in GROUPS[group]['legs'] else 0.
                    require(abs(q[4*leg+1]-target) <= math.radians(.001),
                            f'双足J2抬腿幅值或方向与所选档位不符，源帧{index}')
            if previous and boundaries and boundaries[-1]['after_index'] == index-1:
                step = max(abs(a-b) for a, b in zip(previous[0], q))
                speed = max(map(abs, dq))
                require(step <= math.radians(.1) and speed <= math.radians(1), '双足继续边界的位置/速度不连续')
                boundaries[-1].update(resume_step_deg=math.degrees(step), resume_speed_deg_s=math.degrees(speed))
            if index+1 == HOME or index >= HOME and (index+1-HOME) % HALF == 0:
                require(previous is not None and load == previous[2] == [1.]*4 and
                        max(map(abs, dq+previous[1])) <= 1e-10 and
                        max(abs(a-b) for a, b in zip(previous[0], q)) <= 1e-10,
                        '双足等待点不是实际静止的四腿计划支撑边界')
                completed = max(0, (index+1-HOME)//HALF)
                complete = index+1 == expected_rows
                group = '' if not completed else ('A', 'B')[(completed-1) % 2]
                if group and swing_deg is not None:
                    for leg, sign in enumerate((-1, 1, -1, 1)):
                        endpoint = swing_deg if leg in GROUPS[group]['legs'] else -SUPPORT_DEG
                        require(abs(q[4*leg]-math.radians(sign*endpoint)) <= 1e-9,
                                f'双足J1摆动或支撑端点与所选档位不符，源帧{index}')
                boundaries.append(dict(after_index=index, next_source_index=index+1, time_s=stamp,
                                       kind='complete' if complete else 'ready_for_group' if index+1 == HOME else 'landed_before_group',
                                       group=group,
                                       next_group='' if complete else ('A', 'B')[completed % 2],
                                       completed_groups=completed, resume_step_deg=0., resume_speed_deg_s=0.))
            previous = q, dq, load
            count += 1
    require(count == expected_rows and len(boundaries) == 2*cycles+1 and boundaries[-1]['kind'] == 'complete',
            '双足源样本数或分段等待点数量不符')
    return dict(rows=count, duration_s=(count-1)*.01, source_period_s=7, home_reference_s=3,
                boundaries=boundaries, groups=GROUPS, suction_integration=False,
                contact_source='planned_not_measured', physical_contact_verified=False,
                readiness_source='motor_feedback_only')


def valid(path, identity):
    try:
        meta = json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        details = csv_details(path, identity['cycles'], lift_deg=identity['j2_lift_deg'], swing_deg=identity['j1_swing_deg'])
        return (all(meta.get(key) == value for key, value in identity.items()) and meta.get('csv_sha256') == sha(path)
                and all(meta.get(key) == value for key, value in details.items()))
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, csv.Error):
        return False


def prepared(cycles=2, generate=False, *, lift_deg=None, swing_deg=None):
    identity = context(cycles, lift_deg=lift_deg, swing_deg=swing_deg)
    lift, swing = identity['j2_lift_deg'], identity['j1_swing_deg']
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]
    path = ROOT/'runtime/R5_biped/stages'/f'forward_cycles_{cycles}_{key}.csv'
    if valid(path, identity):
        return path
    require(generate, f'双足J2 {lift}°/J1 {swing}°分段缓存未准备或过期；先在板端执行 '
                      f'bash sim.sh R5 hw biped prepare --cycles {cycles} --lift-angle-deg {lift} '
                      f'--j1-swing-deg {swing}；未发送动作')
    binary = ROOT/'build/R5/r5_biped_export'
    require(binary.is_file(), '缺少双足导出程序；先在板端明确执行R5 hw build')
    emitted = json.loads(subprocess.run([str(binary), '--identity'], check=True, capture_output=True,
                                        text=True, cwd=ROOT, timeout=20).stdout)
    keys = ('version', 'profile', 'stage_revision', 'sample_hz', 'model_sha256', 'source_sha256')
    require(all(emitted.get(key) == identity[key] for key in keys), '双足导出程序身份过期；先板端R5 hw build')
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='prepare_', dir=path.parent) as folder:
        output = Path(folder)/'stages.csv'
        result = subprocess.run([str(binary), '--cycles', str(cycles), '--output', str(output),
                                 '--lift-angle-deg', str(lift), '--j1-swing-deg', str(swing)],
                                check=False, capture_output=True, text=True, cwd=ROOT, timeout=60)
        evidence = path.parent/f'attempt_{time.time_ns()}.exporter.txt'
        evidence.write_text(result.stdout+'\n'+result.stderr, encoding='utf-8')
        require(result.returncode == 0, '双足导出失败，未发布；记录：'+str(evidence))
        emitted = json.loads(Path(str(output)+'.source.json').read_text(encoding='utf-8'))
        require(all(emitted.get(key) == identity[key] for key in (*keys, 'j2_lift_deg', 'j1_swing_deg')),
                '双足导出回执身份不符，未发布')
        details = csv_details(output, cycles, lift_deg=lift, swing_deg=swing)
        meta = dict(identity, **details, csv_sha256=sha(output), hardware_validated=False,
                    source_archive_sha256='82647ac094036e4cc81bf26c35c6ed07be1896bd059562849ca07c3641bbf08e')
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
    require(valid(path, identity), '双足缓存发布后校验失败；未发送动作')
    return path
