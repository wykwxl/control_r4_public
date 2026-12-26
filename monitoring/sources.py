# 功能与用途：有界读取电机、吸盘与单足任务遥测及日志，整理网页展示数据，不操作串口。
"""Bounded telemetry sampling. Never opens serial ports or generates trajectories."""
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import socket
import threading
import time
import uuid
from collections import deque
from controllers.r5.config_path import hardware_config

ROOT = Path(__file__).resolve().parents[1]
IDS = (4, 8, 12, 16)
LEGS = ('左前', '右前', '左后', '右后')
PHASES = dict(WAIT='回零就绪', BRIDGE='准备姿态过渡', VERIFY_START='准备姿态核对',
              RETURN_HOME='回零中', VERIFY_HOME='回零收敛', R5_STAGE_READY='准备姿态保持',
              body_shift='机身前移', body_settle='推身收敛', R5_STAGE_BEFORE_LIFT='抬腿前保持',
              lift='抬腿', travel='前摆', lower='下降', touchdown='落脚',
              R5_STAGE_LANDING_SETTLE='落脚收敛', R5_STAGE_LANDED='落脚后保持',
              done='末态保持', STAGE_COMPLETE='末态保持', CURRENT_HOLD='当前姿态保持',
              FAULT_HOLD='电机故障保持', STAGE_BLOCKED='分段条件未通过')


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def clean(value):
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def config_values(root=ROOT):
    try:
        payload = hardware_config(root).read_bytes()
        values = dict(line.split('=', 1) for line in payload.decode('utf-8-sig').splitlines()
                      if line and not line.startswith('#') and '=' in line)
        return dict(values=values, sha256=hashlib.sha256(payload).hexdigest())
    except (OSError, ValueError, UnicodeError) as error:
        return dict(values={}, error=str(error))


def safe_log_path(root, value):
    """Only motor CSVs below this project's hardware log folder may be tailed."""
    if not isinstance(value, str) or not value:
        return None
    target = Path(value)
    target = target if target.is_absolute() else root/target
    try:
        resolved = target.resolve()
        if not resolved.is_relative_to((root/'logs/hardware').resolve()) or resolved.suffix != '.csv':
            return None
        return resolved
    except (OSError, ValueError):
        return None


def tail_motor(path, now=None, window=65536):
    """Read at most 64 KiB; discard torn rows and incomplete 16-axis frames."""
    now = time.time() if now is None else now
    stat = path.stat()
    with path.open('rb') as stream:
        header = stream.readline(8192).decode('utf-8-sig').strip().split(',')
        header_end = stream.tell()
        offset = max(header_end, stat.st_size-window)
        stream.seek(offset)
        data = stream.read(window)
    if offset > header_end:
        data = data.partition(b'\n')[2]
    index = {name: i for i, name in enumerate(header)}
    required = {'t_s', 'joint', 'state', 'source_index', 'model_q_rad', 'q_ref_rad', 'feedback_nm'}
    if not required.issubset(index):
        raise ValueError('电机日志列不完整')
    frames, group, stamp = [], {}, None
    for row in csv.reader(io.StringIO(data.decode('utf-8', errors='replace'))):
        if len(row) != len(header):
            continue
        try:
            joint = int(row[index['joint']])
            current = row[index['t_s']]
            if joint not in range(1, 17):
                continue
            if current != stamp:
                group, stamp = {}, current
            group[joint] = row
            if len(group) == 16:
                frame = [group[j] for j in range(1, 17)]
                shared = ('state', 'source_index', 'stage_run', 'stage_gate', 'source_phase')
                numbers_ok = all(math.isfinite(float(r[index[k]])) for r in frame
                                 for k in ('t_s', 'model_q_rad', 'q_ref_rad', 'feedback_nm'))
                if numbers_ok and all(all(r[index[k]] == frame[0][index[k]] for r in frame) for k in shared if k in index):
                    frames.append(frame)
        except (ValueError, IndexError):
            continue
    if not frames:
        raise ValueError('日志尾部尚无完整16轴采样')
    frame = frames[-1]

    def num(row, key):
        try:
            value = float(row[index[key]])
            return value if math.isfinite(value) else None
        except (KeyError, ValueError, IndexError):
            return None

    joints = []
    for j, row in enumerate(frame):
        q, target = num(row, 'model_q_rad'), num(row, 'q_ref_rad')
        speed, ref_speed = num(row, 'model_dq_rad_s'), num(row, 'dq_ref_rad_s')
        kp, kd, bias, source = (num(row, k) for k in ('kp', 'kd', 'tau_load_nm', 'tau_source_nm'))
        predicted = None
        if all(finite(v) for v in (q, target, speed, ref_speed, kp, kd, bias, source)):
            predicted = kp*(target-q)+kd*(ref_speed-speed)+source+bias
        budget, torque = num(row, 'budget_nm'), num(row, 'feedback_nm')
        margin = budget-max(abs(torque), abs(predicted)) if all(finite(v) for v in (budget, torque, predicted)) else None
        joints.append(dict(joint=j+1, leg=LEGS[j//4], q_deg=math.degrees(q) if finite(q) else None,
                           target_deg=math.degrees(target) if finite(target) else None,
                           error_deg=math.degrees(target-q) if finite(q) and finite(target) else None,
                           speed_deg_s=math.degrees(speed) if finite(speed) else None, torque_nm=torque,
                           demand_nm=predicted, margin_nm=margin, budget_nm=budget, kp=kp, kd=kd,
                           driver_c=num(row, 'driver_c'), winding_c=num(row, 'winding_c'),
                           fresh=num(row, 'feedback_fresh') == 1,
                           available=num(row, 'channel_available') == 1))
    first = frame[0]
    shared = {key: first[index[key]] for key in ('state', 'source_phase', 'stage_kind', 'gate_reason') if key in index}
    for key in ('source_index', 'stage_run', 'stage_gate', 'dt_ms', 'work_ms', 't_s', 'gate_elapsed_s', 'gate_stable_s'):
        shared[key] = num(first, key)
    shared['index'] = shared.pop('source_index')
    return dict(**shared, joints=joints, file=str(path), age_s=max(0., now-stat.st_mtime),
                valid=True, complete_frame=True, source='csv_tail', frame_time_s=num(first, 't_s'))


class MotorReader:
    """One read-only status datagram per two seconds, shared by every browser."""
    def __init__(self, endpoint='/run/im6014-R5.sock'):
        self.endpoint = endpoint
        self.channel = None

    def close(self):
        if self.channel is not None:
            self.channel.close()
            self.channel = None

    def __call__(self):
        try:
            if self.channel is None:
                self.channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
                self.channel.settimeout(.25)
                self.channel.bind('\0im6014-monitor-'+uuid.uuid4().hex)
                self.channel.connect(self.endpoint)
            self.channel.send(b'status')
            data, _, flags, _ = self.channel.recvmsg(32768)
            if flags & socket.MSG_TRUNC or not data.startswith(b'OK\n'):
                raise ValueError('电机状态回包不完整')
            result = json.loads(data[3:])
            if result.get('model_family') != 'R5':
                raise ValueError('当前电机后台不是R5')
            return result
        except Exception:
            self.close()
            raise


def gas_status(endpoint='/run/im6014-suction.sock'):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as channel:
        channel.settimeout(.4)
        channel.connect(endpoint)
        channel.sendall(json.dumps(dict(action='status', request_id=uuid.uuid4().hex)).encode()+b'\n')
        data = bytearray()
        while b'\n' not in data and len(data) <= 65536:
            part = channel.recv(8192)
            if not part:
                break
            data.extend(part)
    if b'\n' not in data:
        raise ValueError('吸盘状态回包不完整')
    result = json.loads(data.split(b'\n', 1)[0])
    if result.get('ok') is not True:
        raise ValueError(result.get('error', '吸盘状态读取失败'))
    return result['status']


def job_status():
    from coordination import job
    return job.status()


class Sampler:
    def __init__(self, root=ROOT, motor=None, gas=None, task=None, interval=.5):
        self.root, self.interval = Path(root), interval
        self.motor_reader = motor or MotorReader()
        self.gas_reader, self.job_reader = gas or gas_status, task or job_status
        self.lock, self.closed = threading.Lock(), threading.Event()
        self.state, self.history = {}, deque(maxlen=600)
        self.motor, self.gas, self.config = {}, {}, {}
        self.motor_at = self.gas_at = None
        self.motor_error = self.gas_error = ''
        self.next_motor = self.next_gas = self.next_config = 0.
        self.thread = None
        self.sequence = 0
        self.frame_key = self.frame_at = None

    def start(self):
        self.thread = threading.Thread(target=self.run, name='monitor-telemetry', daemon=True)
        self.thread.start()

    def close(self):
        self.closed.set()
        if self.thread:
            self.thread.join(timeout=2)
        if hasattr(self.motor_reader, 'close'):
            self.motor_reader.close()

    def run(self):
        while not self.closed.is_set():
            began = time.monotonic()
            try:
                self.sample()
            except Exception as error:
                with self.lock:
                    self.state['collector_error'] = str(error)
            self.closed.wait(max(.05, self.interval-(time.monotonic()-began)))

    def sample(self):
        now = time.monotonic()
        if now >= self.next_motor:
            self.next_motor = now+2.
            try:
                self.motor = self.motor_reader()
                self.motor_at, self.motor_error = time.monotonic(), ''
            except Exception as error:
                self.motor_error = str(error)
        if now >= self.next_gas:
            self.next_gas = now+1.
            try:
                self.gas = self.gas_reader()
                self.gas_at, self.gas_error = time.monotonic(), ''
            except Exception as error:
                self.gas_error = str(error)
        if now >= self.next_config:
            self.next_config = now+5.
            self.config = config_values(self.root)
        task_error = ''
        try:
            task = self.job_reader()
        except Exception as error:
            task, task_error = dict(active=False, phase='UNAVAILABLE'), str(error)
        now = time.monotonic()
        motor = dict(self.motor)
        motor_age = None if self.motor_at is None else max(0., now-self.motor_at)
        motor.update(status_age_s=motor_age, rpc_error=self.motor_error,
                     status_state=motor.get('state'),
                     status_fresh=not self.motor_error and motor_age is not None and motor_age < 3.)
        logfile = safe_log_path(self.root, motor.get('log'))
        if logfile is not None:
            try:
                tail = tail_motor(logfile)
                session = str(motor.get('stage_session', '')).split('-', 1)[0]
                if logfile.name != 'run_'+session+'.csv':
                    raise ValueError('日志与电机会话不一致')
                motor.update(tail)
                frame_key = (str(logfile), tail['frame_time_s'])
                if frame_key != self.frame_key:
                    self.frame_key, self.frame_at = frame_key, now
                errors = [abs(j['error_deg']) for j in motor['joints'] if finite(j.get('error_deg'))]
                if errors:
                    motor['error_deg'] = max(errors)
            except (OSError, ValueError, UnicodeError) as error:
                motor['log_error'] = str(error)
        motor['frame_progress_age_s'] = None if self.frame_at is None else max(0., now-self.frame_at)
        motor['live'] = bool(motor['status_fresh'] and finite(motor.get('age_s')) and motor['age_s'] < 1.2
                             and finite(motor['frame_progress_age_s']) and motor['frame_progress_age_s'] < 1.2)
        if motor.get('state') in ('STAGE_WAIT', 'STAGE_BLOCKED') and motor.get('joints'):
            margins = [j['margin_nm'] for j in motor['joints'] if finite(j.get('margin_nm'))]
            if margins:
                motor['recalculated_margin_nm'] = min(margins)
        gas = dict(self.gas)
        gas_age = None if self.gas_at is None else max(0., now-self.gas_at)
        gas['status_age_s'], gas['rpc_error'] = gas_age, self.gas_error
        gas['live'] = not self.gas_error and gas_age is not None and gas_age < 1.5
        pressures = {}
        for sid in IDS:
            p = dict(gas.get('pressures', {}).get(str(sid), {}))
            stamp = p.get('sample_at')
            elapsed = now-stamp if finite(stamp) else None
            p['age_s'] = max(0., elapsed) if finite(elapsed) else None
            p['fresh_now'] = bool(gas['live'] and p.get('valid') is True and finite(p.get('pressure_kpa'))
                                  and abs(p['pressure_kpa']) <= 101 and elapsed is not None and 0 <= elapsed <= 1.2)
            pressures[str(sid)] = p
        gas['pressures'] = pressures
        if finite(gas.get('relay_age_s')) and gas_age is not None:
            gas['relay_age_now_s'] = gas['relay_age_s']+gas_age
        self.sequence += 1
        state = clean(dict(sequence=self.sequence, wall_time_ms=int(time.time()*1000), sampled_at=now,
                           motor=motor, gas=gas, task=task, task_read_error=task_error, config=self.config,
                           poll=dict(display_hz=2, motor_status_hz=.5, gas_status_hz=1)))
        trend = clean(dict(sequence=self.sequence, wall_time_ms=state['wall_time_ms'], motor_live=motor['live'],
                           gas_live=gas['live'], dt_ms=motor.get('dt_ms'), work_ms=motor.get('work_ms'),
                           pressures=[pressures[str(sid)].get('pressure_kpa') if pressures[str(sid)]['fresh_now'] else None for sid in IDS],
                           joints=[{key: j.get(key) for key in ('joint', 'q_deg', 'target_deg', 'error_deg',
                                    'speed_deg_s', 'torque_nm', 'demand_nm', 'margin_nm')}
                                   for j in motor.get('joints', [])] if motor['live'] else []))
        with self.lock:
            self.state = state
            self.history.append(trend)

    def snapshot(self):
        with self.lock:
            state = dict(self.state)
        state['collector_age_s'] = max(0., time.monotonic()-state['sampled_at']) if 'sampled_at' in state else None
        return state

    def trends(self, since=0):
        with self.lock:
            return [sample for sample in self.history if sample['sequence'] > since]
