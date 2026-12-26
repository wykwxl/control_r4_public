#!/usr/bin/env python3
# 功能与用途：从登记的R4_1轨迹提取后腿动作并交由原后台回放，用于独立承托下排查后腿跟踪问题。
"""Rear-leg reference replay on the existing R4 backend; no online IK or serial I/O.

Only use with the chassis mechanically supported. BRIDGE first moves all legs
to the original pre-swing pose; during CSV only the selected four axes move.
"""
import argparse
import csv
import hashlib
import importlib.util
import io
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')
SWING = {'lift', 'travel', 'lower', 'touchdown'}
DT = .01
RAMP = .5


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_source(root):
    path = root/'trajectories/R4_1/gait.csv'
    payload = path.read_bytes()
    registry = json.loads((root/'embedded_sim/r4/versions.json').read_text(encoding='utf-8'))
    registered = registry['versions']['R4_1'].get('default_trajectory', {}).get('sha256')
    require(registered is not None, '登记缺少新版R4_1轨迹身份，请同步versions.json和正式CSV')
    require(digest(payload) == registered,
            'R4_1默认CSV与登记身份不一致，先核对上传文件；没有发送控制命令')
    model_hash = digest((root/'embedded_sim/r4/models/climb_robot_r4_torque20.xml').read_bytes())
    stream = io.StringIO(payload.decode('utf-8'))
    identity = stream.readline().rstrip('\r\n')
    require(identity == '# im6014_r4_trajectory version=R4_1 schema=1 rate_hz=100 model_sha256='+model_hash,
            'R4_1参考版本/模型身份不匹配')
    reader = csv.DictReader(stream)
    fields = ['t_s', 'phase', 'swing_leg']
    for suffix in ('_q_cmd_rad', '_dq_cmd_rad_s', '_tau_ff_nm'):
        fields += [f'{leg}_j{j}{suffix}' for leg in LEGS for j in range(1, 5)]
    fields += [leg+'_support' for leg in LEGS]
    require(reader.fieldnames == fields, '参考需要标准55列16轴格式')
    rows = list(reader)
    require(len(rows) > 2 and abs(float(rows[0]['t_s'])) < 1e-9, '参考时间起点无效')
    require(all(abs(float(b['t_s'])-float(a['t_s'])-DT) < 1e-6 for a, b in zip(rows, rows[1:])),
            '源参考不是100Hz')
    return identity, fields, rows, digest(payload)


def source_clock(elapsed, duration, motion_time):
    # Ramp source-time velocity smoothly from 0 to <= requested speed and back.
    speed = duration/(motion_time-RAMP)
    def integral(u):
        return 2.5*u**4-3*u**5+u**6
    if elapsed <= RAMP:
        return speed*RAMP*integral(elapsed/RAMP)
    if elapsed >= motion_time-RAMP:
        return duration-speed*RAMP*integral(max(0., (motion_time-elapsed)/RAMP))
    return speed*(elapsed-.5*RAMP)


def make_plan(root, leg, speed, peak_hold=0.):
    require(leg in LEGS[2:] and speed in (.5, 1.), '仅支持rear_left/rear_right与0.5/1.0速度')
    require(peak_hold in (0., 2.), '顶点保持仅支持0或2秒')
    identity, fields, rows, source_hash = read_source(root)
    leg_index = LEGS.index(leg)
    starts = [i for i, r in enumerate(rows) if r['phase'] == 'lift' and int(r['swing_leg']) == leg_index
              and (not i or rows[i-1]['phase'] != 'lift' or rows[i-1]['swing_leg'] != r['swing_leg'])]
    require(len(starts) == 1 and starts[0] > 0, '默认参考必须含所选后腿的一次完整摆动')
    begin = starts[0]-1
    end = starts[0]
    while end < len(rows) and rows[end]['phase'] in SWING and int(rows[end]['swing_leg']) == leg_index:
        end += 1
    require(end < len(rows) and rows[end-1]['phase'] == 'touchdown', '所选后腿没有完整落脚阶段')
    clip = rows[begin:end]
    qkeys = fields[3:19]
    source_q = [[float(r[k]) for k in qkeys] for r in clip]
    baseline = source_q[0]
    duration = (len(clip)-1)*DT
    ticks = math.ceil((duration/speed+RAMP)/DT-1e-9)
    motion_time = ticks*DT
    axes = range(4*leg_index, 4*leg_index+4)
    frames = [(list(baseline), 'diagnostic_ready', -1)]*101  # 1s pre-hold
    positions = []
    if peak_hold:
        # Stop at the original maximum lift-joint angle; do not add amplitude.
        lift_axis = 4*leg_index+1
        peak = max(range(len(clip)), key=lambda i: abs(source_q[i][lift_axis]))
        require(0 < peak < len(clip)-1 and clip[peak]['phase'] == 'travel',
                '原参考最大抬腿角不在travel内部，拒绝自动插入保持')
        for first, last in ((0, peak), (peak, len(clip)-1)):
            part_duration = (last-first)*DT
            part_ticks = math.ceil((part_duration/speed+RAMP)/DT-1e-9)
            for tick in range(1, part_ticks+1):
                position = first+source_clock(tick*DT, part_duration, part_ticks*DT)/DT
                positions.append((position, False))
            if first == 0:
                positions += [(float(peak), True)]*round(peak_hold/DT)
    else:
        positions = [(source_clock(tick*DT, duration, motion_time)/DT, False)
                     for tick in range(1, ticks+1)]
    for position, holding_peak in positions:
        position = min(len(clip)-1., max(0., position))
        lower = min(int(position), len(clip)-1)
        upper = min(lower+1, len(clip)-1)
        fraction = position-lower
        q = list(baseline)
        for j in axes:
            q[j] = source_q[lower][j]+fraction*(source_q[upper][j]-source_q[lower][j])
        phase = clip[lower]['phase'] if clip[lower]['phase'] in SWING else 'diagnostic_ready'
        if holding_peak:
            phase = 'peak_hold'
        frames.append((q, phase, leg_index if phase in SWING or holding_peak else -1))
    final = list(baseline)
    for j in axes:
        final[j] = source_q[-1][j]
    frames += [(final, 'done', -1)]*100  # 1s terminal hold; no automatic release
    config_path = root/'runtime/R4_1/hardware.conf'
    config_bytes = config_path.read_bytes()
    cfg = dict(line.split('=', 1) for line in config_bytes.decode().splitlines()
               if line.strip() and not line.lstrip().startswith('#'))
    low = [math.radians(float(x)) for x in cfg['lower_deg'].split(',')]
    high = [math.radians(float(x)) for x in cfg['upper_deg'].split(',')]
    require(len(low) == len(high) == 16, '硬件范围需要16轴')
    limit_setting = cfg.get('joint_angle_limits_enabled', 'false').strip()
    require(limit_setting in ('true', 'false'), 'joint_angle_limits_enabled须为true/false')
    limits_enabled = limit_setting == 'true'
    stream = io.StringIO(newline='')
    stream.write(identity+'\n')
    writer = csv.writer(stream, lineterminator='\n')
    writer.writerow(fields)
    previous = frames[0][0]
    max_rates = [0.]*16
    for index, (q, phase, swing) in enumerate(frames):
        require(all(math.isfinite(v) and (not limits_enabled or low[j]-1e-9 <= v <= high[j]+1e-9) for j, v in enumerate(q)),
                '诊断角度超出现有硬件范围；没有修改限位')
        dq = [(a-b)/DT for a, b in zip(q, previous)] if index else [0.]*16
        for j, value in enumerate(dq):
            max_rates[j] = max(max_rates[j], abs(value))
        load = [0 if l == swing else 1 for l in range(4)]
        values = [index*DT, phase, swing]+q+dq+[0.]*16+load
        writer.writerow([format(v, '.12g') if isinstance(v, float) else v for v in values])
        previous = q
    for j in axes:
        source_max = max(abs(b[j]-a[j])/DT for a, b in zip(source_q, source_q[1:]))
        require(max_rates[j] <= source_max*speed+1e-7, '诊断速度超过所选原参考速度上限')
    summary = dict(version='R4_1', diagnostic_only=True, mechanical_chassis_support_required=True,
                   leg=leg, channel=leg_index+1, joints=list(range(4*leg_index+1, 4*leg_index+5)),
                   motor_ids=[5, 6, 7, 8], speed_scale=speed, rows=len(frames),
                   duration_s=(len(frames)-1)*DT, source_sha256=source_hash,
                   source_interval_s=[float(clip[0]['t_s']), float(clip[-1]['t_s'])],
                   config_sha256=digest(config_bytes), joint_angle_limits_enabled=limits_enabled, other_12_axes_fixed_during_csv=True,
                   all_axes_bridge_to_original_pre_swing_pose=True,
                   angle_ranges_deg={str(j+1): [math.degrees(min(q[j] for q, _, _ in frames)),
                                               math.degrees(max(q[j] for q, _, _ in frames))] for j in axes},
                   max_dq_deg_s={str(j+1): math.degrees(max_rates[j]) for j in axes})
    payload = stream.getvalue().encode()
    summary['csv_sha256'] = digest(payload)
    if peak_hold:
        summary['peak_hold_s'] = peak_hold
        summary['peak_hold_source_time_s'] = float(clip[peak]['t_s'])
        summary['peak_hold_model_q_deg'] = [math.degrees(source_q[peak][j]) for j in axes]
    return payload, summary


def atomic_save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        require(path.read_bytes() == data, '已有诊断文件内容不一致，拒绝覆盖：'+str(path))
        return
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.rear_', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(data)
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def prepare(root, leg, speed, peak_hold=0.):
    payload, summary = make_plan(root, leg, speed, peak_hold)
    path = root/'runtime/R4_1/diagnostics'/f'{leg}_{int(speed*100):03d}_{summary["csv_sha256"][:12]}.csv'
    atomic_save(path, payload)
    atomic_save(Path(str(path)+'.manifest.json'), (json.dumps(summary, ensure_ascii=False, indent=2)+'\n').encode())
    return path, summary


def client(root):
    os.environ['IM6014_R4_VERSION'] = 'R4_1'
    spec = importlib.util.spec_from_file_location('rear_diagnostic_client', root/'controllers/r4/service.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def submit(api, path):
    status = api.status()
    require(status.get('support_control_revision', 0) >= 1,
            '后台仍为旧版；承托并停止服务，在板端hw build后重新service-start')
    require(status.get('shared_r4_backend') and 'R4_1' in status.get('supported_gaits', []),
            '需要已运行的R4共用后台；脚本不自动使能或重启服务')
    require(status.get('ready') and status['state'] in ('WAIT', 'MOTION_HOLD', 'CURRENT_HOLD'),
            '后台正在运动，先等待完成或hold；本次没有提交诊断')
    active_config = Path(status['config'])
    if not active_config.is_absolute():
        active_config = api.ROOT/active_config
    require(active_config.resolve() == api.CONFIG.resolve(), '后台使用的配置来自另一目录，先核对服务路径')
    request = f'run-gait R4_1 1 {path}'
    require(len(request.encode()) <= 256, '诊断路径超过IPC长度限制')
    return api.call(request), status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('prepare', 'run'))
    parser.add_argument('--leg', required=True, choices=LEGS[2:])
    parser.add_argument('--speed', type=float, choices=(.5, 1.), default=.5)
    parser.add_argument('--peak-hold', type=float, choices=(0., 2.), default=0.,
                        help='hold the original maximum lift angle for 2s, with smooth deceleration/restart')
    parser.add_argument('--no-watch', action='store_true')
    args = parser.parse_args()
    path, summary = prepare(ROOT, args.leg, args.speed, args.peak_hold)
    print('后腿独立诊断；仅用于机械承托状态。准备阶段四腿先桥接至原摆腿前姿态。', flush=True)
    print(f'正式CSV仅J{summary["joints"][0]}..J{summary["joints"][-1]}运动，其余12轴固定目标并持续支撑。', flush=True)
    print(f'leg={args.leg} speed={args.speed} samples={summary["rows"]} duration={summary["duration_s"]:.2f}s\n轨迹={path}', flush=True)
    print('目标角范围deg='+json.dumps(summary['angle_ranges_deg']), flush=True)
    if args.peak_hold:
        print(f'最大抬腿角处保持{args.peak_hold:.0f}s；保持角deg={summary["peak_hold_model_q_deg"]}', flush=True)
    if args.action == 'prepare':
        return 0
    api = client(ROOT)
    reply, status = submit(api, path)
    print(reply, flush=True)
    print('硬件日志='+status['log'], flush=True)
    record = dict(plan=str(path), leg=args.leg, speed=args.speed, log=status['log'], submitted_unix=time.time())
    if args.peak_hold:
        record['peak_hold_s'] = args.peak_hold
    (path.parent/'last_run.json').write_text(json.dumps(record, ensure_ascii=False, indent=2)+'\n')
    return api.watch(finish=True) if sys.stdout.isatty() and not args.no_watch else 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, RuntimeError, ValueError, KeyError, csv.Error) as error:
        print('后腿诊断：'+str(error), file=sys.stderr)
        sys.exit(1)
