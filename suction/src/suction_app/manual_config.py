# 功能与用途：管理四个吸盘的ID、端口、配置身份和独立手动参数，不初始化电机标定。
"""Independent manual settings. Never initializes motor calibration."""
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import stat

from .config import SensorConfig
from .protocol import SensorError
from .relay import RelayConfig

PROJECT = Path(__file__).resolve().parents[3]
SUCTION = PROJECT/'suction'
CONFIG = PROJECT/'runtime/suction/hardware.json'
TEMPLATE = SUCTION/'config/manual.example.json'
UNIT = 'im6014-suction.service'
SOCKET = '/run/im6014-suction.sock' if getattr(os, 'geteuid', lambda: -1)() == 0 else f'/tmp/im6014-suction-{getattr(os, "getuid", lambda: 0)()}.sock'
IDS = (4, 8, 12, 16)
FEET = {4: 'front_left', 8: 'rear_right', 12: 'front_right', 16: 'rear_left'}
LABELS = {4: '左前', 8: '右后', 12: '右前', 16: '左后'}
KIND = 'IM6014_SUCTION_MANUAL_V1'


def initialize():
    CONFIG.parent.mkdir(parents=True, exist_ok=True)
    try:
        with CONFIG.open('xb') as stream:
            stream.write(TEMPLATE.read_bytes())
        CONFIG.chmod(0o600)
    except FileExistsError:
        pass


def selected_ids(values):
    if values == ['all']:
        return list(IDS)
    if not values or any(str(v) not in ('4', '8', '12', '16') for v in values):
        raise SensorError('按传感器ID选择：4左前、8右后、12右前、16左后；多个ID用空格分隔，或all')
    result = [int(v) for v in values]
    if len(result) != len(set(result)):
        raise SensorError('传感器ID不能重复')
    return result


@dataclass(frozen=True)
class ManualSettings:
    path: Path
    sha256: str
    sensor: SensorConfig
    relay: RelayConfig
    expected_version: int
    interval: float
    relay_interval: float
    cups: dict


def load_settings(path=CONFIG):
    try:
        payload = Path(path).read_bytes()
        raw = json.loads(payload.decode('utf-8-sig'))
        if type(raw['schema']) is not int or raw['schema'] != 1 or raw['service_exit_policy'] != 'preserve_outputs':
            raise ValueError('schema／退出策略不符')
        source = raw['sensor']
        if source['model'] != 'JC-101-RS485-P':
            raise ValueError('传感器型号不符')
        sensor = SensorConfig(source['model'], 'PNP', str(source['port']), int(source['baud']), 4, float(source['timeout_seconds']))
        if sensor.baud not in (9600, 19200, 38400, 115200):
            raise ValueError('传感器波特率不支持')
        relay = RelayConfig.from_dict(raw['relay'])
        if raw['relay']['model'] != 'Waveshare Modbus RTU Relay (B)' or relay.channels != 8:
            raise ValueError('须为微雪B款八路继电器')
        if not 0.05 <= sensor.timeout <= 5 or not 0.05 <= relay.timeout <= 5:
            raise ValueError('通信超时须为0.05～5秒')
        interval, relay_interval = float(raw['sample_interval_seconds']), float(raw['relay_poll_interval_seconds'])
        if not all(math.isfinite(v) and 0.1 <= v <= 10 for v in (interval, relay_interval)):
            raise ValueError('轮询间隔须为0.1～10秒')
        cups = {}
        for cup in raw['cups']:
            sid = cup['sensor_id']
            if type(sid) is not int or sid not in IDS or sid in cups:
                raise ValueError('传感器ID须为不重复的4／8／12／16')
            if (cup['foot'] != FEET[sid] or type(cup['pump_channel']) is not int or type(cup['vent_channel']) is not int or
                    cup['pump_channel'] != sid//4 or cup['vent_channel'] != sid//4+4 or
                    cup['pump_contact'] != 'NO' or cup['vent_contact'] != 'NO'):
                raise ValueError('脚位／泵阀映射与用户确认的COM+NO接法不符')
            cups[sid] = dict(cup)
        if set(cups) != set(IDS):
            raise ValueError('四脚映射不完整')
        ports = [sensor.port, relay.port]
        if any(not p.startswith('/dev/') or Path(p).name in ('ttyFIQ0', 'console', 'tty') for p in ports):
            raise ValueError('端口无效或为控制台')
        if len({os.path.realpath(p) for p in ports}) != 2:
            raise ValueError('压力传感器和继电器不能使用同一串口')
        if type(raw['relay']['expected_version']) is not int or not 0 <= raw['relay']['expected_version'] <= 65535:
            raise ValueError('继电器固件版本须为16位整数')
        return ManualSettings(Path(path).resolve(), hashlib.sha256(payload).hexdigest(), sensor, relay,
                              int(raw['relay']['expected_version']), interval, relay_interval, cups)
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise SensorError('吸盘配置无效：'+str(error)) from error


def check_ports(settings):
    """Reject console, regular files, aliases and configured motor channels."""
    motor_ports = set()
    for path in (PROJECT/'runtime/R4_1/hardware.conf', PROJECT/'runtime/R5/hardware.conf'):
        if path.is_file():
            for line in path.read_text(encoding='utf-8').splitlines():
                if line.startswith('port_') and '=' in line:
                    value = line.split('=', 1)[1].strip()
                    if value.startswith('/dev/'):
                        motor_ports.add(os.path.realpath(value))
    devices = []
    for port in (settings.sensor.port, settings.relay.port):
        if os.path.realpath(port) in motor_ports:
            raise SensorError('吸盘端口与电机端口重合，拒绝打开：'+port)
        info = os.stat(port)
        if not stat.S_ISCHR(info.st_mode):
            raise SensorError('不是串口字符设备：'+port)
        devices.append(info.st_rdev)
    if len(set(devices)) != 2:
        raise SensorError('吸盘两端口指向同一设备')
