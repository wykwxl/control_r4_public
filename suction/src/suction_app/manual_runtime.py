# 功能与用途：运行独立吸盘后台，独占气路串口并采集压力、处理IPC和单足或双足吸盘许可。
"""Independent pressure reader and local IPC server; owns only suction UARTs."""
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import socket
import stat
import threading
import time

from .manual_config import CONFIG, FEET, IDS, KIND, PROJECT, SOCKET, SUCTION, check_ports
from .manual_engine import ManualEngine
from .manual_gait import DEFAULT_AFTER_ZERO_SECONDS, GAIT_REVISION, ManualGaitMonitor, after_zero_seconds
from .stage_control import STAGE_REVISION, SuctionStageController, load_policy
from .biped_stage_control import BIPED_STAGE_REVISION, BipedSuctionStageController, select_stage
from .protocol import SensorError, signed_u16
from .sensor import JC101Sensor
from .transport import LinuxRS485Transport
from .waveshare_relay import WaveshareEightRelay


def wall_time():
    return datetime.now().astimezone().isoformat(timespec='milliseconds')


class PressureReader(threading.Thread):
    """One owner of the sensor bus; never writes sensors, relays or motors."""
    def __init__(self, transport, settings, shutdown, path):
        super().__init__(name='suction-pressure', daemon=True)
        self.transport, self.settings, self.shutdown, self.path = transport, settings, shutdown, path
        self.guard = threading.Lock()
        self.fatal = None
        self.values = {sid: {'pressure_kpa': None, 'valid': False, 'error': '等待首次采样', 'sample_at': None,
                             'last_ok_at': None, 'wall_time': None} for sid in IDS}

    def snapshot(self):
        now = time.monotonic()
        with self.guard:
            return {str(sid): dict(value, age_s=None if value['last_ok_at'] is None else round(now-value['last_ok_at'], 3),
                                  fresh=value['valid'] and value['last_ok_at'] is not None and
                                  now-value['last_ok_at'] <= max(1.0, 4*self.settings.interval))
                    for sid, value in self.values.items()}

    def run(self):
        unit_checked = {}
        try:
            with self.path.open('x', encoding='utf-8', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(('wall_time', 'monotonic_s', 'sensor_id', 'foot', 'pressure_kpa', 'raw', 'valid', 'error'))
                while not self.shutdown.is_set():
                    started = time.monotonic()
                    for sid in IDS:
                        if self.shutdown.is_set():
                            break
                        raw = pressure = None
                        error = None
                        try:
                            sensor = JC101Sensor(self.transport, sid)
                            if time.monotonic()-unit_checked.get(sid, -float('inf')) >= 5:
                                if sensor.read(0x0015)[0] != 1:
                                    raise SensorError('单位不是kPa，未换算压力')
                                unit_checked[sid] = time.monotonic()
                            raw = sensor.read_pressure_raw()
                            pressure = signed_u16(raw)/10
                            if not -101 <= pressure <= 101:
                                raise SensorError('压力超出JC-101可显示范围')
                        except (OSError, SensorError) as exc:
                            error = str(exc)
                        now, stamp = time.monotonic(), wall_time()
                        with self.guard:
                            prior = self.values[sid]
                            self.values[sid] = dict(pressure_kpa=pressure if error is None else prior['pressure_kpa'],
                                                   valid=error is None, error=error, sample_at=now,
                                                   last_ok_at=now if error is None else prior['last_ok_at'], wall_time=stamp)
                        writer.writerow((stamp, f'{now:.6f}', sid, FEET[sid], pressure if error is None else '',
                                         raw if raw is not None else '', int(error is None), error or ''))
                    stream.flush()
                    self.shutdown.wait(max(0, self.settings.interval-(time.monotonic()-started)))
        except Exception as error:
            self.fatal = str(error)
            print('压力记录线程异常：'+self.fatal+'；泵阀输出保持，未自动动作。', flush=True)


def serve(settings):
    if not os.name == 'posix':
        raise SensorError('吸盘后台须在Linux驱动板运行')
    import fcntl
    check_ports(settings)
    try:
        stage_policy, stage_error = load_policy(), None
    except SensorError as error:
        # Invalid optional stage policy disables only the new interface.
        stage_policy, stage_error = None, str(error)
    folder = SUCTION/'log'
    for child in ('data', 'records', 'runtime'):
        (folder/child).mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
    pressure_log = folder/'data'/f'manual_{stamp}.csv'
    events_path = folder/'records'/'manual_events.jsonl'
    shutdown = threading.Event()

    def stop_signal(_signum, _frame):
        shutdown.set()

    previous_signals = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    socket_path = Path(SOCKET)
    lock_path = socket_path.with_suffix('.lock')
    with lock_path.open('a') as ownership:
        try:
            fcntl.flock(ownership.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            raise SensorError('另一个吸盘后台已运行；没有打开串口') from error
        # Configure/own the two UARTs; no startup output writes.
        with LinuxRS485Transport(settings.sensor) as sensor_bus, LinuxRS485Transport(settings.relay) as relay_bus:
            engine = ManualEngine(WaveshareEightRelay(relay_bus, settings.relay), settings)
            engine.verify_identity()
            engine.refresh()
            stage = SuctionStageController(engine, stage_policy) if stage_policy is not None else None
            biped_stage = BipedSuctionStageController(engine, stage_policy) if stage_policy is not None else None
            reader = PressureReader(sensor_bus, settings, shutdown, pressure_log)
            gait = ManualGaitMonitor(max_sample_gap_seconds=max(1.0, 4*settings.interval))
            if socket_path.exists() or socket_path.is_symlink():
                if not stat.S_ISSOCK(socket_path.lstat().st_mode):
                    raise SensorError('socket路径被非socket文件占用，拒绝覆盖')
                socket_path.unlink()
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener, events_path.open('a', encoding='utf-8') as events:
                listener.bind(SOCKET)
                socket_path.chmod(0o600)
                listener.listen(8)
                listener.settimeout(0.1)

                def event(kind, **fields):
                    events.write(json.dumps(dict(wall_time=wall_time(), kind=kind, **fields), ensure_ascii=False)+'\n')
                    events.flush()

                last_gait_signature = None
                last_stage_revision = None
                last_biped_revision = None

                def biped_status(pressures):
                    nonlocal last_biped_revision
                    if biped_stage is None:
                        return dict(available=False, revision=BIPED_STAGE_REVISION, active=False,
                                    body_ready=False, swing_ready=False, error=stage_error, motor_control=False)
                    observed = biped_stage.snapshot(pressures, reader.fatal)
                    signature = observed['session'], observed['state_revision']
                    if signature != last_biped_revision:
                        event('suction_biped_stage_state', **observed)
                        last_biped_revision = signature
                    return observed

                def stage_status(pressures):
                    nonlocal last_stage_revision
                    if stage is None:
                        return dict(available=False, revision=STAGE_REVISION, active=False,
                                    body_ready=False, swing_ready=False, error=stage_error, motor_control=False)
                    observed = stage.snapshot(pressures, reader.fatal)
                    signature = (observed['session'], observed['state_revision'])
                    if signature != last_stage_revision:
                        event('suction_stage_state', **observed)
                        last_stage_revision = signature
                    return observed

                def gait_status(pressures):
                    nonlocal last_gait_signature
                    coils = engine.coils
                    relay_ok = engine.error is None and coils is not None
                    if relay_ok and gait.target is not None:
                        relay_ok = all(coils[sid//4-1] == (sid != gait.target) and
                                       coils[sid//4+3] == (sid == gait.target) for sid in IDS)
                    observed = gait.snapshot(pressures, relay_ok=relay_ok, pressure_error=reader.fatal)
                    signature = (observed['request_id'], observed['target_id'], observed['phase'], observed['reason'])
                    if signature != last_gait_signature:
                        event('gait_readiness', **observed)
                        last_gait_signature = signature
                    return observed

                def status():
                    now = time.monotonic()
                    coils = engine.coils
                    pressures = reader.snapshot()
                    return dict(kind=KIND, project_root=str(PROJECT), config=str(settings.path), config_sha256=settings.sha256,
                                pid=os.getpid(), pressures=pressures, pressure_monitor_error=reader.fatal,
                                coils=coils, relay_error=engine.error, relay_identity=engine.identity,
                                relay_age_s=None if engine.observed_at is None else round(now-engine.observed_at, 3),
                                pressure_log=str(pressure_log), event_log=str(events_path),
                                exit_policy='preserve_outputs', automatic_control=False,
                                gait_revision=GAIT_REVISION, gait=gait_status(pressures),
                                stage_control_revision=STAGE_REVISION, stage=stage_status(pressures),
                                biped_stage_control_revision=BIPED_STAGE_REVISION, biped_stage=biped_status(pressures))

                for sig in previous_signals:
                    signal.signal(sig, stop_signal)
                reader.start()
                next_relay = time.monotonic()+settings.relay_interval
                last_error = None
                event('service_started', config=str(settings.path), config_sha256=settings.sha256, coils=engine.coils,
                      pressure_log=str(pressure_log), startup_output_writes=0)
                print('吸盘手动后台就绪：启动只读回；按ID 4左前、8右后、12右前、16左后操作。', flush=True)
                try:
                    while not shutdown.is_set():
                        try:
                            connection, _ = listener.accept()
                        except socket.timeout:
                            connection = None
                        if connection is not None:
                            with connection:
                                connection.settimeout(1)
                                request = {}
                                try:
                                    payload = bytearray()
                                    while b'\n' not in payload and len(payload) < 8192:
                                        chunk = connection.recv(8192-len(payload))
                                        if not chunk:
                                            break
                                        payload.extend(chunk)
                                    if b'\n' not in payload:
                                        raise SensorError('请求不完整或过长；未执行')
                                    decoded = json.loads(payload.split(b'\n', 1)[0])
                                    if not isinstance(decoded, dict):
                                        raise SensorError('请求格式错误')
                                    request = decoded
                                    action = request.get('action')
                                    if action == 'status':
                                        reply = dict(ok=True, status=status())
                                    else:
                                        if shutdown.is_set():
                                            raise SensorError('服务正在停止，未发新的泵阀动作')
                                        if (request.get('config_sha256') != settings.sha256 or
                                                request.get('project_root') != str(PROJECT) or request.get('config') != str(settings.path)):
                                            raise SensorError('客户端与运行配置不符；输出继续保持，显式重启读取配置')
                                        ids = request.get('ids')
                                        if not isinstance(ids, list) or any(type(v) is not int for v in ids):
                                            raise SensorError('须提供传感器ID列表')
                                        if action in ('suction_stage', 'suction_biped_stage'):
                                            if stage_policy is None:
                                                raise SensorError(stage_error)
                                            controller = select_stage(action, request, stage, biped_stage)
                                            event('stage_command_requested', request_id=request.get('request_id'),
                                                  stage_command=request.get('stage_command'), ids=ids,
                                                  profile='r5_biped' if action == 'suction_biped_stage' else 'single_leg')
                                            previous_sequence = controller.command_seq
                                            try:
                                                result = controller.command(request, reader.snapshot, lambda: reader.fatal)
                                            finally:
                                                if controller.command_seq != previous_sequence:
                                                    gait.invalidate('吸盘分段任务接管，旧逐腿提示已清除')
                                        elif action == 'gait':
                                            target = request.get('target')
                                            if not ((target == 'finish' and ids == []) or
                                                    (type(target) is int and target in IDS and ids == [target])):
                                                raise SensorError('gait只接受单ID或finish')
                                            wait_seconds = after_zero_seconds(request.get('after_zero_s', DEFAULT_AFTER_ZERO_SECONDS))
                                            event('command_requested', request_id=request.get('request_id'), action=action,
                                                  target=target, ids=ids, after_zero_s=wait_seconds)
                                            gait.invalidate('换步未确认；先核对八路线圈', phase='unconfirmed')
                                            if stage is not None:
                                                stage.invalidate('原gait手动命令接管，分段许可取消')
                                            if biped_stage is not None:
                                                biped_stage.invalidate('原gait手动命令接管，双足许可取消')
                                            result = engine.gait(target)
                                            gait.start(target, request.get('request_id'), wait_seconds)
                                        elif action in ('pump', 'off', 'vent'):
                                            event('command_requested', request_id=request.get('request_id'), action=action, ids=ids)
                                            gait.invalidate('独立pump／off／vent命令接管，逐腿提示已清除')
                                            if stage is not None:
                                                stage.invalidate('独立pump/off/vent接管，分段许可取消')
                                            if biped_stage is not None:
                                                biped_stage.invalidate('独立pump/off/vent接管，双足许可取消')
                                            result = engine.execute(action, ids)
                                        else:
                                            raise SensorError('仅接受suction_stage／suction_biped_stage／gait／pump／off／vent')
                                        event('command_confirmed', request_id=request.get('request_id'), **result)
                                        reply = dict(ok=True, result=result, status=status())
                                except (SensorError, OSError, ValueError, TypeError, KeyError) as error:
                                    event('command_error', request_id=request.get('request_id'), error=str(error))
                                    reply = dict(ok=False, error=str(error), status=status())
                                try:
                                    connection.sendall(json.dumps(reply, ensure_ascii=False, allow_nan=False).encode()+b'\n')
                                except OSError:
                                    # Client exit cannot cancel or replay a completed relay transaction.
                                    pass
                        if time.monotonic() >= next_relay and not shutdown.is_set():
                            try:
                                engine.refresh()
                            except (SensorError, OSError):
                                pass
                            if engine.error != last_error:
                                event('relay_read_state', error=engine.error, coils=engine.coils)
                                last_error = engine.error
                            next_relay = time.monotonic()+settings.relay_interval
                        pressures = reader.snapshot()
                        gait_status(pressures)
                        stage_status(pressures)
                        biped_status(pressures)
                finally:
                    shutdown.set()
                    reader.join(timeout=2*settings.sensor.timeout+1)
                    engine.close()
                    event('service_stopped', output_writes=0, last_coils=engine.coils,
                          note='输出保持原状态；off与vent须单独明确下发')
                    socket_path.unlink(missing_ok=True)
                    for sig, handler in previous_signals.items():
                        signal.signal(sig, handler)
                    print('吸盘后台停止；没有切换继电器，泵阀可能仍通电，电机状态未改变。', flush=True)
    return 0
