#!/usr/bin/env python3
# 功能与用途：通过现有R5后台执行指定关节release/lock并保存诊断回执，用于手动调姿与标定准备。
"""R5 selected-joint release client. Uses the resident R5 backend only."""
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


def selection(action, values):
    if [value.lower() for value in values] == ['all']:
        if action != 'lock':
            raise RuntimeError('全机卸力使用 R5 hw service-stop；release须指定关节')
        return list(range(16)), 'all'
    indices = []
    for value in values:
        match = re.fullmatch(r'J([1-9]|1[0-6])', value.upper())
        if not match:
            raise RuntimeError('关节编号须为J1～J16')
        indices.append(int(match[1])-1)
    if len(indices) != len(set(indices)):
        raise RuntimeError('关节不能重复，例如 release J2 J4')
    return indices, ' '.join(str(j+1) for j in indices)


def client():
    spec = importlib.util.spec_from_file_location('r5_manual_client', ROOT/'controllers/r5/service.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def require_ready(api, current):
    if current.get('fault_hold'):
        raise RuntimeError('后台处于FAULT_HOLD，动作冻结、可通信通道保持；失联轴无法保证支撑：'+current.get('fault_reason',''))
    api.require_family(current)
    api.require_fault_policy(current)
    if not current.get('shared_r5_backend') or not current.get('joint_release_supported') or current.get('joint_release_revision', 0) < 1:
        raise RuntimeError('R5后台缺少逐关节释放能力；未发送请求。请查看R5 hw status')
    if not current.get('joint_release_ready') or current.get('home_angle_limits_disabled'):
        raise RuntimeError('后台正在运动或回零未完成；等待WAIT，或hold后再操作')
    if not current.get('foc_confirmed') or current.get('foc_ready') != 16:
        raise RuntimeError('需要16轴FOC反馈全部确认')
    for key in ('target_deg', 'q_deg'):
        values = current.get(key, [])
        if len(values) != 16 or not all(math.isfinite(float(v)) for v in values):
            raise RuntimeError('后台16轴目标/反馈不完整')
    for key in ('released_joints', 'relocking_joints'):
        if len(current.get(key, [])) != 16:
            raise RuntimeError('后台释放/锁回清单不完整')


class BackendUnavailable(RuntimeError):
    def __init__(self, message, summary, original):
        super().__init__(message)
        self.summary = summary
        self.original = str(original)


def backend_unavailable(backend_log, original):
    summary = {}
    if backend_log:
        try:
            log = Path(backend_log)
            path = Path(str(log if log.is_absolute() else ROOT/log)+'.session.txt').resolve()
            if path.is_relative_to((ROOT/'logs/hardware').resolve()):
                with path.open(encoding='utf-8', errors='replace') as stream:
                    fields = dict(line.split('=', 1) for line in stream.read(65536).splitlines() if '=' in line)
                summary = {key: fields[key] for key in ('state', 'outcome', 'abort_reason', 'release_requested') if key in fields}
                summary['path'] = str(path)
        except (OSError, ValueError):
            pass
    if summary.get('outcome') == 'aborted':
        message = 'R5后台故障退出并已尝试全机STOP；原因：'+(summary.get('abort_reason') or '会话未记录原因')
    elif summary.get('outcome') == 'released':
        message = 'R5后台会话已结束并尝试撤力；未自动重启或继续动作'
    else:
        message = '与R5后台的连接中断，支撑状态无法确认；请承托机器并查看 R5 hw logs'
    if summary.get('path'):
        message += '；会话='+summary['path']
    return BackendUnavailable(message, summary, original)


def await_applied(api, request_id, action, indices, backend_log):
    deadline = time.monotonic()+3
    while True:
        try:
            state = api.status()
        except OSError as error:
            raise backend_unavailable(backend_log, error) from error
        api.require_family(state)
        if state.get('fault_hold'):
            raise RuntimeError('请求期间后台进入FAULT_HOLD，不能确认释放/锁回完成；可通信通道保持，失联轴不保证支撑：'+state.get('fault_reason',''))
        if state.get('joint_request_id') != request_id:
            raise RuntimeError('已有其他关节释放/锁定请求；请用R5 hw status查看当前状态')
        if state.get('manual_applied_request_id', -1) >= request_id:
            released = state.get('released_joints', [])
            relocking = state.get('relocking_joints', [])
            if len(released) != 16 or len(relocking) != 16:
                raise RuntimeError('后台关节清单不完整，请用R5 hw status检查')
            if action == 'release' and all(released[j] for j in indices):
                return state
            if action == 'lock' and all(not released[j] and not relocking[j] for j in indices):
                return state
        if time.monotonic() >= deadline:
            raise RuntimeError('请求已提交，但尚未确认执行完成；未自动撤力、锁定或重发，请用R5 hw status检查')
        time.sleep(.025)


def main(arguments=None):
    parser = argparse.ArgumentParser(description='R5手动关节诊断：释放指定轴，其他轴保留支撑目标；lock在当前实际角度恢复刚性')
    parser.add_argument('action', choices=('release', 'lock'))
    parser.add_argument('joints', nargs='+', help='J1..J16，可多个；lock all锁回全部释放轴')
    args = parser.parse_args(arguments)
    indices, wire = selection(args.action, args.joints)
    api = client()
    try:
        current = api.status()
    except OSError as error:
        raise RuntimeError('R5后台未就绪；先执行 bash sim.sh R5 hw service-start 并等待WAIT') from error
    require_ready(api, current)
    folder = ROOT/'logs/diagnostics/R5/joints';folder.mkdir(parents=True, exist_ok=True)
    path = folder/f'manual_{time.time_ns()}.json'
    record = dict(profile='SELECTED_JOINT_MANUAL_RELEASE_V1', model_family='R5',
                  model_sha256=current['model_sha256'], created_utc=datetime.now(timezone.utc).isoformat(),
                  action=args.action, joints=[j+1 for j in indices], before_target_deg=current['target_deg'],
                  before_q_deg=current['q_deg'], before_released_joints=current['released_joints'],
                  config=current['config'], config_sha256=hashlib.sha256(api.CONFIG.read_bytes()).hexdigest(),
                  backend_log=current.get('log'), support_policy='unselected_motor_position_pd',
                  released_axis_command='FOC_Kp0_Kd0_tau0_no_load_compensation',
                  external_hand_force_measured=False, outcome='pending')
    write_record(path, record)
    try:
        try:
            reply = api.call(args.action+' '+wire)
        except OSError as error:
            raise backend_unavailable(record['backend_log'], error) from error
        match = re.search(r'\bmanual_id=(\d+)', reply)
        if not match:
            raise RuntimeError('后台未返回释放/锁定编号；未重发，请用R5 hw status检查')
        record.update(outcome='accepted', joint_request_id=int(match[1]), reply=reply)
        write_record(path, record)
        final = await_applied(api, record['joint_request_id'], args.action, indices, record['backend_log'])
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
        print('实时角度与电机反馈：bash sim.sh R5 hw watch；电机反馈不等于手动施力。', flush=True)
        print('诊断记录='+str(path), flush=True)
        return 0
    except KeyboardInterrupt:
        record['outcome'] = 'client_detached';write_record(path, record)
        print('已退出客户端；释放/锁定状态保留。查看R5 hw status，全机撤力用R5 hw service-stop。', flush=True)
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
        print('R5关节释放诊断：'+str(error), file=sys.stderr);sys.exit(1)
