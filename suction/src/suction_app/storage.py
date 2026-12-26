# 功能与用途：备份吸盘配置并校验待恢复文件，用于维护和回滚。
"""Configuration backup and restore-file validation."""
import datetime as dt
import json
import os
from pathlib import Path

from .protocol import SensorError, signed_u16
from .sensor import MODES, TEST_REGISTERS, ordered_bounds


def write_backup(sensor_config, registers, path):
    path = Path(path)
    data = {
        "schema": 1,
        "model": sensor_config.model,
        "output_type": sensor_config.output_type,
        "port": sensor_config.port,
        "slave": sensor_config.slave,
        "baud": sensor_config.baud,
        "timestamp": dt.datetime.now().astimezone().isoformat(),
        "registers": {"%04X" % key: value for key, value in registers.items()},
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False, indent=2)
        handle.flush()
        os.fsync(handle.fileno())
    print("配置备份: " + str(path.resolve()))
    return path


def load_restore(path, sensor_config):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        saved = {int(key, 16): value for key, value in data["registers"].items()}
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
        raise SensorError("备份文件读取失败或格式错误: " + str(path)) from exc
    accepted_models = (sensor_config.model, "JC-101-RS485")
    backup_output_type = data.get("output_type")
    if (
        data.get("schema") != 1
        or data.get("model") not in accepted_models
        or backup_output_type not in (None, sensor_config.output_type)
        or data.get("slave") != sensor_config.slave
        or data.get("baud") != sensor_config.baud
    ):
        raise SensorError("备份型号、从站地址或波特率与当前项目不匹配")
    try:
        if any(type(saved[reg]) is not int or not 0 <= saved[reg] <= 65535 for reg in (*TEST_REGISTERS, 0x15)):
            raise ValueError("invalid register")
        if saved[0x13] not in MODES or saved[0x16] not in (0, 1):
            raise ValueError("invalid mode")
        if any(not -1010 <= signed_u16(saved[reg]) <= 1010 for reg in (0x10, 0x11, 0x12)):
            raise ValueError("invalid pressure")
        ordered_bounds(
            signed_u16(saved[0x12]), signed_u16(saved[0x11]),
            signed_u16(saved[0x12]), signed_u16(saved[0x11]),
        )
    except (KeyError, ValueError, TypeError) as exc:
        raise SensorError("备份寄存器参数不合法") from exc
    return saved
