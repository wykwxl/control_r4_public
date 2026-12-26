#!/usr/bin/env python3
# 功能与用途：生成从零位开始的一腿或两腿J2隔离抬腿参考并由R4后台执行，用于承托条件下的关节诊断。
"""HOME-based J2 isolation for one/two legs, using registered gait lift peaks.

No serial I/O, compiler, body-pose feedback or propulsion. Other joint targets
stay HOME. Mechanical chassis support is required, especially for paired legs.
"""
import argparse
import csv
import hashlib
import importlib.util
import io
import itertools
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')
SHORT = ('FL', 'FR', 'RL', 'RR')
DT = .01
PROFILE = 'HOME_J2_ONLY_V1'


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def select_legs(names):
    aliases = {**dict(zip(SHORT, LEGS)), **dict(zip(LEGS, LEGS))}
    require(1 <= len(names) <= 2 and all(n in aliases for n in names),
            '选择一条或两条腿：FL/FR/RL/RR，或对应完整英文名')
    legs = [aliases[n] for n in names]
    require(len(set(legs)) == len(legs), '不能重复选择同一条腿')
    return tuple(l for l in LEGS if l in legs)


def source_bytes(root, gait):
    require(gait in ('R4_1', 'R4_2'), '须选择R4_1或R4_2')
    path = root/'trajectories'/gait/'gait.csv'
    payload = path.read_bytes()
    registry = json.loads((root/'embedded_sim/r4/versions.json').read_text(encoding='utf-8'))
    if gait == 'R4_1':
        registered = registry['versions'][gait]['default_trajectory']['sha256']
    else:
        meta = json.loads(Path(str(path)+'.manifest.json').read_text(encoding='utf-8'))
        require(meta['version'] == gait and meta['profile'] == 'J140_A090_J4_HOME_HOLD', 'R4_2参考身份不符')
        registered = meta['csv_sha256'].lower()
    require(digest(payload) == registered, '正式参考内容与登记不符；未发送运动请求')
    model = digest((root/'embedded_sim/r4/models/climb_robot_r4_torque20.xml').read_bytes())
    return payload, model


def source(root, gait):
    payload, model = source_bytes(root, gait)
    stream = io.StringIO(payload.decode('utf-8'))
    identity = stream.readline().strip()
    require(identity == f'# im6014_r4_trajectory version={gait} schema=1 rate_hz=100 model_sha256={model}',
            '正式参考模型/版本/频率不匹配')
    fields = ['t_s', 'phase', 'swing_leg']
    for suffix in ('_q_cmd_rad', '_dq_cmd_rad_s', '_tau_ff_nm'):
        fields += [f'{leg}_j{j}{suffix}' for leg in LEGS for j in range(1, 5)]
    fields += [leg+'_support' for leg in LEGS]
    reader = csv.DictReader(stream)
    require(reader.fieldnames == fields, '参考需要55列标准格式')
    rows = list(reader)
    times = [float(r['t_s']) for r in rows]
    require(len(rows) > 2 and abs(times[0]) < 1e-9 and
            all(math.isfinite(t) for t in times) and
            all(abs(b-a-DT) < 1e-6 for a, b in zip(times, times[1:])), '参考不是有限100Hz序列')
    peaks = []
    for index, leg in enumerate(LEGS):
        eligible = [r for r in rows if int(r['swing_leg']) == index] if gait == 'R4_1' else rows
        require(bool(eligible), '正式参考缺少所选腿')
        values = [float(r[fields[4+4*index]]) for r in eligible]
        require(all(math.isfinite(v) for v in values), '参考抬腿角度非有限值')
        peak = max(values, key=abs)
        require(0 < peak < math.pi/2 if index % 2 == 0 else -math.pi/2 < peak < 0,
                '抬腿峰值方向或幅值异常')
        peaks.append(peak)
    return identity, fields, peaks, digest(payload), model


def validate_options(legs, rise, peak_hold):
    require(tuple(legs) == select_legs(legs), '腿选择须按标准顺序')
    require(math.isfinite(rise) and 2 <= rise <= 10 and abs(rise*100-round(rise*100)) < 1e-6,
            '抬/落时间须为2～10秒，精度0.01秒')
    require(math.isfinite(peak_hold) and 1 <= peak_hold <= 30 and abs(peak_hold*100-round(peak_hold*100)) < 1e-6,
            '顶点保持须为1～30秒，精度0.01秒')


def make_plan(root, gait, legs, rise=2., peak_hold=3.):
    validate_options(legs, rise, peak_hold)
    identity, fields, peaks, source_hash, model = source(root, gait)
    config = (root/'runtime/R4_1/hardware.conf').read_bytes()
    cfg = dict(line.strip().split('=', 1) for line in config.decode('utf-8').splitlines()
               if line.strip() and not line.lstrip().startswith('#') and '=' in line)
    low = [math.radians(float(v)) for v in cfg['lower_deg'].split(',')]
    high = [math.radians(float(v)) for v in cfg['upper_deg'].split(',')]
    require(len(low) == len(high) == 16 and all(math.isfinite(v) for v in low+high), '限位需要16轴有限数值')
    limit_setting = cfg.get('joint_angle_limits_enabled', 'false').strip()
    require(limit_setting in ('true', 'false'), 'joint_angle_limits_enabled须为true/false')
    limits_enabled = limit_setting == 'true'
    selected = [LEGS.index(l) for l in legs]
    targets = [0.]*16
    for l in selected:
        targets[4*l+1] = peaks[l]
    require(not limits_enabled or all(low[j] <= min(0., v) <= max(0., v) <= high[j] for j, v in enumerate(targets)),
            'HOME或抬腿目标超出现有限位；未修改范围')
    up, hold = round(rise/DT), round(peak_hold/DT)
    stream = io.StringIO(newline='');stream.write(identity+'\n')
    writer = csv.writer(stream, lineterminator='\n');writer.writerow(fields)
    end = 200+2*up+hold
    for tick in range(end+1):
        # Quintic position/analytic velocity: no velocity step at the apex.
        if tick <= 100:
            phase, f, df = 'DIAG_READY', 0., 0.
        elif tick < 100+up:
            u = (tick-100)/up
            phase, f, df = 'DIAG_LIFT', 10*u**3-15*u**4+6*u**5, 30*u*u*(1-u)**2/rise
        elif tick <= 100+up+hold:
            phase, f, df = 'DIAG_PEAK_HOLD', 1., 0.
        elif tick < 100+2*up+hold:
            u = (tick-100-up-hold)/up
            phase, f, df = 'DIAG_LOWER', 1-(10*u**3-15*u**4+6*u**5), -30*u*u*(1-u)**2/rise
        else:
            phase, f, df = 'DIAG_DONE', 0., 0.
        active = phase in ('DIAG_LIFT', 'DIAG_PEAK_HOLD', 'DIAG_LOWER')
        loads = [0 if active and l in selected else 1 for l in range(4)]
        swing = selected[0] if active and len(selected) == 1 else -1
        writer.writerow([f'{tick*DT:.2f}', phase, swing]+[f'{v*f:.12g}' for v in targets]+
                        [f'{v*df:.12g}' for v in targets]+[0]*16+loads)
    info = dict(profile=PROFILE, version=gait, legs=list(legs), rise_s=rise, peak_hold_s=peak_hold,
                rows=end+1, duration_s=end*DT, source_csv_sha256=source_hash, model_sha256=model,
                config_file_sha256=digest(config), configured_file_budget_nm=cfg['torque_budget_nm'],
                joint_angle_limits_enabled=limits_enabled,
                generator_sha256=digest(Path(__file__).read_bytes()),
                target_deg=[math.degrees(v) for v in targets],
                frozen_axes='all except selected J2; J1/J3/J4 and unselected legs stay HOME zero',
                lift_reference='full registered J2 peak; quintic HOME-to-peak-to-HOME isolation',
                world_body_pose_locked=False, contact_source='planned_not_measured', hardware_approved=False)
    return stream.getvalue().encode('utf-8'), info


def publish(path, payload):
    """Flush a completed file before publishing its final cache name."""
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='wb', dir=path.parent, prefix='.stationary_', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(payload);stream.flush();os.fsync(stream.fileno())
        require(temporary.read_bytes() == payload, '诊断文件落盘内容不符；未发布，请检查存储')
        temporary.replace(path)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def prepared(root, gait, legs, rise=2., peak_hold=3., generate=False, rebuild=False):
    validate_options(legs, rise, peak_hold)
    require(not rebuild or generate, '--rebuild仅用于prepare，不用于run')
    source_payload, model = source_bytes(root, gait)
    context = dict(profile=PROFILE, version=gait, legs=list(legs), rise_s=float(rise), peak_hold_s=float(peak_hold),
                   source_csv_sha256=digest(source_payload), model_sha256=model,
                   config_file_sha256=digest((root/'runtime/R4_1/hardware.conf').read_bytes()),
                   generator_sha256=digest(Path(__file__).read_bytes()))
    key = digest(json.dumps(context, sort_keys=True).encode())[:20]
    label = '_'.join(SHORT[LEGS.index(l)] for l in legs)
    path = root/'runtime'/gait/'diagnostics'/f'stationary_{label}_{key}.csv'
    manifest = Path(str(path)+'.manifest.json')
    if rebuild and (path.exists() or manifest.exists()):
        backup = path.parent/'cache_backups'/str(time.time_ns())
        backup.mkdir(parents=True, exist_ok=False)
        for prior in (path, manifest):
            if prior.exists():prior.replace(backup/prior.name)
        print('旧诊断缓存已备份='+str(backup), flush=True)
    if path.exists() or manifest.exists():
        require(path.is_file() and manifest.is_file(), '诊断CSV/清单不完整；拒绝覆盖及执行')
        saved = json.loads(manifest.read_text(encoding='utf-8'))
        payload = path.read_bytes()
        recovery = f'；请执行 R4 hw diag prepare --gait {gait} --legs {" ".join(legs)} --rise {rise:g} --peak-hold {peak_hold:g} --rebuild'
        require(bool(payload) and b'\x00' not in payload, '诊断CSV为空或含NUL字节：'+str(path)+recovery)
        mismatch = [k for k, v in context.items() if saved.get(k) != v]
        require(not mismatch, '诊断清单身份不符：'+','.join(mismatch)+recovery)
        require(saved.get('csv_sha256') == digest(payload), '诊断CSV哈希不符：'+str(path)+recovery)
        if generate:
            payload, info = make_plan(root, gait, legs, rise, peak_hold)
            require(saved == dict(info, csv_sha256=digest(payload)), '诊断缓存与规划不符；拒绝覆盖')
        # Runtime verifies the prepared bytes and identities only. CSV parsing
        # and curve generation happen offline, before the servo is started.
        return path, saved
    require(generate, '缺少该诊断缓存；先执行 R4 hw diag prepare 使用相同参数，或prepare --all；没有发送运动请求')
    payload, info = make_plan(root, gait, legs, rise, peak_hold)
    expected = dict(info, csv_sha256=digest(payload))
    path.parent.mkdir(parents=True, exist_ok=True)
    publish(path, payload)
    publish(manifest, (json.dumps(expected, ensure_ascii=False, indent=2)+'\n').encode('utf-8'))
    return path, expected


def client(root):
    spec = importlib.util.spec_from_file_location('r4_stationary_client', root/'controllers/r4/service.py')
    module = importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def submit(api, root, gait, path):
    current = api.status()
    require(current.get('support_control_revision', 0) >= 1,
            '后台仍为旧版；承托并停止服务，在板端hw build后重新service-start')
    require(current.get('shared_r4_backend') and gait in current.get('supported_gaits', []), '需要现有两步态共用后台')
    require(current.get('ready') and current.get('state') == 'WAIT' and current.get('home_verified'),
            '每次诊断前先执行 R4 hw home，等待验证完成并进入WAIT')
    require(Path(current['config']).resolve() == (root/'runtime/R4_1/hardware.conf').resolve(), '后台未使用本项目共用配置')
    require(len(current['target_deg']) == 16 and
            all(math.isfinite(float(q)) and abs(float(q)) <= .5 for q in current['target_deg']), '后台目标不在HOME')
    request = f'run-gait {gait} 0 {path}'
    require(len(request.encode()) <= 256 and not any(c in str(path) for c in ('\n', '\r')), '轨迹请求路径无效或过长')
    print(api.call(request), flush=True)


def main(arguments=None):
    parser = argparse.ArgumentParser(description='Mechanically supported stationary lift; other joints retain HOME targets; no measured body-pose lock')
    parser.add_argument('action', choices=('prepare', 'run'))
    parser.add_argument('--gait', choices=('R4_1', 'R4_2'))
    parser.add_argument('--legs', nargs='+')
    parser.add_argument('--all', action='store_true', help='prepare all 20 default one/two-leg selections')
    parser.add_argument('--rise', type=float, default=2., help='seconds per lift/lower, 2..10')
    parser.add_argument('--peak-hold', type=float, default=3., help='seconds, 1..30')
    parser.add_argument('--no-watch', action='store_true')
    parser.add_argument('--rebuild', action='store_true', help='prepare only: back up same-name cache and regenerate on this board')
    args = parser.parse_args(arguments)
    require(not args.rebuild or args.action == 'prepare', '--rebuild仅用于prepare；run不修复或生成文件')
    if args.all:
        require(args.action == 'prepare' and not args.gait and not args.legs, '--all仅用于prepare，不能同时指定gait/legs')
        choices = [(g, legs) for g in ('R4_1', 'R4_2') for n in (1, 2) for legs in itertools.combinations(LEGS, n)]
    else:
        require(args.gait and args.legs, '须同时指定 --gait R4_1|R4_2 --legs FL [RR]')
        choices = [(args.gait, select_legs(args.legs))]
    for gait, legs in choices:
        path, meta = prepared(ROOT, gait, legs, args.rise, args.peak_hold, generate=args.action == 'prepare', rebuild=args.rebuild)
        print(f'{gait} 原地J2隔离抬腿 {"+".join(legs)}：目标角度deg={meta["target_deg"]}；参考={path}', flush=True)
        if args.action == 'run':
            print('需机械承托；J1/J3/J4及未选腿保持HOME。没有机身姿态闭环，双腿抬起不保证静态稳定。', flush=True)
            api = client(ROOT);submit(api, ROOT, gait, path)
            return api.watch(finish=True) if sys.stdout.isatty() and not args.no_watch else 0
    print('已准备；未编译、未启停后台、未发送电机命令。', flush=True)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, RuntimeError, ValueError, KeyError, csv.Error) as error:
        print('原地诊断：'+str(error), file=sys.stderr);sys.exit(1)
