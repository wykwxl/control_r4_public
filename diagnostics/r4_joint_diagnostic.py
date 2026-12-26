#!/usr/bin/env python3
# 功能与用途：通过现有R4后台释放或按当前角度锁回指定关节，用于手动调整姿态；不直接访问串口。
"""Selected-joint manual release/lock client; no serial access or motion plan."""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib.util
import math
from pathlib import Path
import re
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
# 客户端既能按文件启动，也会被测试按路径载入。只从同目录加载输出工具。
_spec = importlib.util.spec_from_file_location("joint_output", Path(__file__).with_name("joint_output.py"))
_output = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_output)
write_record = _output.write_record
show = _output.show


def joint_index(value):
    match = re.fullmatch(r'J([1-9]|1[0-6])', value.upper())
    if not match:
        raise argparse.ArgumentTypeError('关节编号须为J1～J16')
    return int(match[1])-1


def selection(action, values):
    if [value.lower() for value in values] == ['all']:
        if action != 'lock':
            raise RuntimeError('全机卸力请使用 R4 hw service-stop；release须指定关节')
        return list(range(16)), 'all'
    try:
        indices = [joint_index(value) for value in values]
    except argparse.ArgumentTypeError as error:
        raise RuntimeError(str(error)) from error
    if len(indices) != len(set(indices)):
        raise RuntimeError('关节不能重复，例如 release J2 J4')
    return indices, ' '.join(str(j+1) for j in indices)


def client(root):
    spec = importlib.util.spec_from_file_location('r4_joint_client', root/'controllers/r4/service.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def require_ready(current, root):
    if current.get('fault_hold'):
        raise RuntimeError('后台处于FAULT_HOLD，动作冻结、可通信通道保持；失联轴无法保证支撑：'+current.get('fault_reason',''))
    if (current.get('support_control_revision',0)<8 or not current.get('runtime_fault_hold_supported')):
        raise RuntimeError('后台仍为旧版运行异常撤力策略；先承托并service-stop，板端R4 hw build后再service-start，当前控制未更改')
    if not current.get('shared_r4_backend') or not current.get('joint_release_supported'):
        raise RuntimeError('后台缺少版本7逐关节释放功能；先承托并service-stop，板端R4_1 hw build后再service-start')
    if not current.get('joint_release_ready') or current.get('home_angle_limits_disabled'):
        raise RuntimeError('后台正在运动或回零未完成；等待WAIT，或hold后再操作')
    if not current.get('foc_confirmed') or current.get('foc_ready') != 16:
        raise RuntimeError('需要16轴FOC反馈全部确认')
    if Path(current.get('config', '')).resolve() != (root/'runtime/R4_1/hardware.conf').resolve():
        raise RuntimeError('后台未使用本项目共用标定配置')
    for key in ('target_deg', 'q_deg'):
        values = current.get(key, [])
        if len(values) != 16 or not all(math.isfinite(float(v)) for v in values):
            raise RuntimeError('后台16轴目标/反馈不完整')
    if len(current.get('released_joints', [])) != 16:
        raise RuntimeError('后台释放轴清单不完整')


class BackendUnavailable(RuntimeError):
    def __init__(self, message, summary, original):
        super().__init__(message)
        self.summary = summary
        self.original = str(original)


def backend_unavailable(root, backend_log, original):
    summary = {}
    if backend_log:
        try:
            log = Path(backend_log)
            path = Path(str(log if log.is_absolute() else root/log)+'.session.txt').resolve()
            if path.is_relative_to((root/'logs/hardware').resolve()):
                with path.open(encoding='utf-8', errors='replace') as stream:
                    fields = dict(line.split('=', 1) for line in stream.read(65536).splitlines() if '=' in line)
                summary = {key: fields[key] for key in ('state', 'outcome', 'abort_reason', 'release_requested') if key in fields}
                summary['path'] = str(path)
        except (OSError, ValueError):
            pass
    if summary.get('outcome') == 'aborted':
        message = '后台故障退出并已尝试全机STOP；原因：'+(summary.get('abort_reason') or '会话未记录原因')
    elif summary.get('outcome') == 'released':
        message = '后台会话已结束并尝试撤力；未自动重启或继续动作'
    else:
        message = '与后台的连接中断，当前支撑状态无法确认；请承托机器并查看 R4 hw logs'
    if summary.get('path'):
        message += '；会话='+summary['path']
    return BackendUnavailable(message, summary, original)


def await_applied(api, request_id, action, indices, *, root, backend_log):
    deadline = time.monotonic()+3
    while True:
        try:
            state = api.status()
        except OSError as error:
            raise backend_unavailable(root, backend_log, error) from error
        if state.get('fault_hold'):
            raise RuntimeError('请求期间后台进入FAULT_HOLD，不能确认释放/锁回完成；可通信通道保持，失联轴不保证支撑：'+state.get('fault_reason',''))
        if state.get('joint_request_id') != request_id:
            raise RuntimeError('已有其他关节释放/锁定请求；请用R4 hw status查看当前状态')
        if state.get('manual_applied_request_id', -1) >= request_id:
            released = state.get('released_joints', [])
            relocking = state.get('relocking_joints', [])
            if len(released) != 16 or len(relocking) != 16:
                raise RuntimeError('后台关节清单不完整，请用R4 hw status检查')
            if action == 'release' and all(released[j] for j in indices):
                return state
            if action == 'lock' and all(not released[j] and not relocking[j] for j in indices):
                return state
        if time.monotonic() >= deadline:
            raise RuntimeError('请求已提交，但尚未确认执行完成；未自动撤力、锁定或重发，请用R4 hw status检查')
        time.sleep(.025)


def main(arguments=None):
    parser = argparse.ArgumentParser(description='R4手动关节诊断：释放指定轴，其他轴保留原目标；lock在当前实际角度恢复刚性')
    parser.add_argument('action', choices=('release', 'lock'))
    parser.add_argument('joints', nargs='+', help='J1..J16，可多个；lock all锁回全部释放轴')
    args = parser.parse_args(arguments)
    indices, wire = selection(args.action, args.joints)
    api = client(ROOT)
    try:
        current = api.status()
    except (OSError, TimeoutError) as error:
        raise RuntimeError('共用后台未就绪；先执行 bash sim.sh R4 hw service-start 并等待WAIT') from error
    require_ready(current, ROOT)
    folder = ROOT/'logs/diagnostics/joints';folder.mkdir(parents=True, exist_ok=True)
    path = folder/f'manual_{time.time_ns()}.json'
    record = dict(profile='SELECTED_JOINT_MANUAL_RELEASE_V1', created_utc=datetime.now(timezone.utc).isoformat(),
                  action=args.action, joints=[j+1 for j in indices], before_target_deg=current['target_deg'],
                  before_q_deg=current['q_deg'], before_released_joints=current['released_joints'],
                  config=current['config'], config_sha256=hashlib.sha256((ROOT/'runtime/R4_1/hardware.conf').read_bytes()).hexdigest(),
                  backend_log=current.get('log'), support_policy='unselected_motor_position_pd',
                  released_axis_command='FOC_Kp0_Kd0_tau0_no_load_compensation',
                  external_hand_force_measured=False, outcome='pending')
    write_record(path, record)
    try:
        try:
            reply = api.call(args.action+' '+wire)
        except OSError as error:
            raise backend_unavailable(ROOT, record['backend_log'], error) from error
        match = re.search(r'\bmanual_id=(\d+)', reply)
        if not match:
            raise RuntimeError('后台未返回释放/锁定编号；未重发，请用R4 hw status检查')
        record.update(outcome='accepted', joint_request_id=int(match[1]), reply=reply)
        write_record(path, record)
        final = await_applied(api, record['joint_request_id'], args.action, indices, root=ROOT, backend_log=record['backend_log'])
        record.update(outcome='applied', final_state=final['state'], final_q_deg=final['q_deg'],
                      final_target_deg=final['target_deg'], released_joints=final['released_joints'],
                      relocking_joints=final['relocking_joints'], release_delta_deg=final['release_delta_deg'],
                      wire_kp=final['wire_kp'], wire_kd=final['wire_kd'], wire_torque_nm=final['torque_command_nm'])
        write_record(path, record)
        if args.action == 'release':
            print('已释放指定关节；手动调整角度，持续释放直到显式lock或全机停止。', flush=True)
        else:
            print('已按当前实际角度锁回指定关节；增益已用1秒恢复，不返回原角度。', flush=True)
        show(final)
        print('实时角度与电机反馈：bash sim.sh R4 hw watch；电机反馈不等于手动施力。', flush=True)
        print('诊断记录='+str(path), flush=True)
        return 0
    except KeyboardInterrupt:
        record['outcome'] = 'client_detached';write_record(path, record)
        print('已退出客户端；释放/锁定状态保留。查看R4 hw status，全机撤力用R4 hw service-stop。', flush=True)
        return 130
    except (OSError, RuntimeError, ValueError) as error:
        record.update(outcome='error', error=str(error))
        if isinstance(error, BackendUnavailable):
            record.update(backend_session=error.summary, connection_error=error.original)
        write_record(path, record)
        raise


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, RuntimeError, ValueError) as error:
        print('关节释放诊断：'+str(error), file=sys.stderr);sys.exit(1)
