# 功能与用途：读取已结束的70° PID采集任务，导出匹配的原生采样和任务记录。
import csv
import io
import itertools
import json
import math
from pathlib import Path
import tempfile
import uuid
import zipfile


PID_LOG_DIR = Path('logs/combined_pid70')
PID_BASELINE = 'baseline'
PID_J2_BIAS_VARIANT = 'j2_bias75'
PID_J6_BIAS_VARIANT = 'j6_bias75'
PID_FRONT_BIAS_VARIANT = 'front_bias75'
PID_THREE_LEG_VARIANT = 'three_leg_bias'
PID_THREE_LEG_35_VARIANT = 'three_leg_bias35'
PID_DEFAULT_VARIANT = PID_THREE_LEG_35_VARIANT
PID_KP_VARIANT = 'j6_kp28'
PID_VARIANT_LABELS = {
    PID_BASELINE: '70°基线',
    PID_J2_BIAS_VARIANT: '左前 J2 上摆反向偏置减弱25%（最多1.20 N·m）',
    PID_J6_BIAS_VARIANT: '右前 J6 上摆反向偏置减弱25%',
    PID_FRONT_BIAS_VARIANT: '左右前腿 J2＋J6 上摆反向偏置减弱25%（J2最多1.20 N·m）',
    PID_THREE_LEG_VARIANT: '左前 J2＋右前 J6＋右后 J14 上摆偏置试验（25%／25%／35%）',
    PID_THREE_LEG_35_VARIANT: '左前 J2＋右前 J6＋右后 J14 均减弱35%（各上限1.80 N·m）',
    PID_KP_VARIANT: 'J6摆动Kp28后备',
}


def require_native_logging(motor):
    sample = motor.get('control_sample') or {}
    log = motor.get('async_csv') or {}
    if not motor.get('log') or 't_s' not in sample or log.get('error') != 'none' or log.get('finished'):
        raise RuntimeError('电机原生100Hz日志未就绪，请在PID采集前核对电机后台和日志状态')


def require_pid_trial_motor(motor, variant):
    require_native_logging(motor)
    if variant == PID_BASELINE:
        return
    if variant == PID_THREE_LEG_35_VARIANT:
        joint, minimum_revision, ready = 'J2/J6/J14（35%）', 5, 'r5_pid70_three_leg_35_trial_config_ready'
    elif variant == PID_THREE_LEG_VARIANT:
        joint, minimum_revision, ready = 'J2/J6/J14', 4, 'r5_pid70_three_leg_trial_config_ready'
    elif variant == PID_FRONT_BIAS_VARIANT:
        joint, minimum_revision, ready = 'J2/J6', 3, 'r5_pid70_front_trial_config_ready'
    else:
        left_front = variant == PID_J2_BIAS_VARIANT
        joint = 'J2' if left_front else 'J6'
        minimum_revision = 2 if left_front else 1
        ready = 'r5_pid70_j2_trial_config_ready' if left_front else 'r5_pid70_trial_config_ready'
    revision = motor.get('r5_pid70_trial_revision')
    if type(revision) is not int or revision < minimum_revision:
        raise RuntimeError(f'电机后台缺少70° {joint}试验支持，请在维护窗口重新构建R5并启动回零')
    if motor.get(ready) is not True:
        raise RuntimeError(f'70° {joint}试验要求板端基准为{joint}摆动Kp25/Kd0.4，且J10试验为off')


def trial_record(journal):
    state = {}
    end_time = None
    with journal.open(encoding='utf-8') as stream:
        for line in stream:
            if not line.strip():
                continue
            state = json.loads(line)
            anchor = state.get('anchor', {})
            motor = state.get('motor', {})
            sample = motor.get('control_sample') or {}
            run = anchor.get('motor_run')
            cycle_time = sample.get('t_s')
            if (type(run) is int and type(cycle_time) in (int, float) and math.isfinite(cycle_time) and
                    (motor.get('stage_session'), motor.get('stage_run'), motor.get('log')) ==
                    (anchor.get('motor_session'), run, state.get('motor_log')) and sample.get('stage_run') == run and
                    motor.get('stage_pid70_trial', PID_BASELINE) == state.get('pid_variant', PID_BASELINE)):
                end_time = cycle_time
    if state.get('pid_trial') is not True:
        raise ValueError('未找到此70° PID采集任务')
    if state.get('active') is not False:
        raise ValueError('请在本轮PID采集结束后导出')
    if end_time is None:
        raise ValueError('任务未记录到可确认的电机运行采样')
    return state, end_time


def write_motor_frames(source, output, run, end_time):
    reader = csv.reader(source)
    header = next(reader, [])
    try:
        time_column, run_column, joint_column, gait_column = (
            header.index(field) for field in ('t_s', 'stage_run', 'joint', 'gait'))
    except ValueError as error:
        raise ValueError('原生电机日志缺少运行号或采样字段') from error
    writer = csv.writer(output, lineterminator='\n')
    writer.writerow(header)
    expected_joints = [str(joint) for joint in range(1, 17)]
    run = str(run)
    frame_count = incomplete_frames = 0
    last_time = None
    for stamp, frame in itertools.groupby(reader, lambda row: row[time_column] if len(row) > time_column else ''):
        rows = list(frame)
        if not stamp or not any(len(row) > run_column and row[run_column] == run for row in rows):
            continue
        time_s = float(stamp)
        if time_s > end_time:
            break
        if any(len(row) != len(header) or row[run_column] != run for row in rows):
            incomplete_frames += 1
            continue
        if any(row[gait_column] != 'R5_1' for row in rows):
            continue
        if [row[joint_column] for row in rows] != expected_joints:
            incomplete_frames += 1
            continue
        writer.writerows(rows)
        frame_count += 1
        last_time = time_s
    if not frame_count:
        raise ValueError('本轮原生电机日志没有完整的16轴采样帧')
    return dict(frame_count=frame_count, incomplete_frames=incomplete_frames,
                last_exported_t_s=last_time, last_observed_t_s=end_time)


def export_capture(root, log_dir, job_id=None):
    pattern = '*_'+uuid.UUID(job_id).hex+'.jsonl' if job_id else '*.jsonl'
    journal = max(log_dir.glob(pattern), key=lambda entry: entry.stat().st_mtime_ns, default=None)
    if journal is None:
        raise ValueError('未找到70° PID采集任务日志')
    state, end_time = trial_record(journal)
    anchor = state['anchor']
    motor_log = root/Path(state['motor_log'])
    archive_path = journal.with_suffix('.zip')
    with tempfile.NamedTemporaryFile(dir=log_dir, prefix='.pid-export-', delete=False) as temp:
        temp_path = Path(temp.name)
    try:
        with motor_log.open(encoding='utf-8', newline='') as source, \
                zipfile.ZipFile(temp_path, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
            with archive.open('motor.csv', 'w', force_zip64=True) as member, \
                    io.TextIOWrapper(member, encoding='utf-8', newline='') as output:
                summary = write_motor_frames(source, output, anchor['motor_run'], end_time)
            summary.update(job=state['job'], phase=state['phase'], motor_session=anchor['motor_session'],
                           motor_run=anchor['motor_run'], trajectory_sha256=state['trajectory_sha256'],
                           motor_config_file_sha256=state['motor_config_file_sha256'],
                           pid_variant=state.get('pid_variant', PID_BASELINE),
                           lift_joint_peaks_deg=state['lift_joint_peaks_deg'])
            archive.write(journal, 'task.jsonl')
            archive.writestr('capture.json', json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
        temp_path.replace(archive_path)
    finally:
        temp_path.unlink(missing_ok=True)
    return archive_path
