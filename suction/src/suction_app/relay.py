# 功能与用途：实现中盛四路RS485继电器协议，用于原设备维护和输出回读。
"""Zhongsheng four-channel RS485 relay protocol from the supplied V3.0 manual."""
from dataclasses import dataclass
from pathlib import Path
import struct

from .protocol import SensorError, crc16, decode_reply, frame


BAUD_CODES = {0: 4800, 1: 9600, 2: 14400, 3: 19200,
              4: 38400, 5: 56000, 6: 57600, 7: 115200}


@dataclass(frozen=True)
class RelayConfig:
    port: str
    baud: int
    slave: int
    timeout: float
    channels: int

    @classmethod
    def from_dict(cls, data, port=None, baud=None, slave=None):
        try:
            result = cls(
                port=str(port if port is not None else data["port"]),
                baud=int(baud if baud is not None else data["baud"]),
                slave=int(slave if slave is not None else data["slave"]),
                timeout=float(data["timeout_seconds"]),
                channels=int(data["channels"]),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise SensorError("relay 配置缺失或格式错误: %s" % exc) from exc
        if not result.port.startswith("/dev/") or Path(result.port).name in ("ttyFIQ0", "console", "tty"):
            raise SensorError("继电器串口节点无效或是控制台: " + result.port)
        if result.baud not in (4800, 9600, 19200, 38400, 57600, 115200):
            raise SensorError("继电器波特率不支持当前串口驱动: %d" % result.baud)
        if not 1 <= result.slave <= 255 or not 0 < result.timeout <= 30:
            raise SensorError("继电器地址或超时配置无效")
        if result.channels not in (4, 8):
            raise SensorError("继电器通道数只能为 4 或 8")
        return result


class FourChannelRelay:
    def __init__(self, transport, config):
        if config.channels != 4:
            raise SensorError("四路继电器驱动不能用于八路模块")
        self.transport = transport
        self.config = config

    def read_coils(self):
        request = struct.pack(">BBHH", self.config.slave, 1, 0, 4)
        reply = self.transport.exchange(frame(request), 1)
        if len(reply) < 5 or crc16(reply[:-2]) != int.from_bytes(reply[-2:], "little"):
            raise SensorError("四路线圈响应长度或 CRC 错误")
        if reply[0] != self.config.slave:
            raise SensorError("继电器响应地址不匹配")
        if reply[1] == 0x81:
            if len(reply) != 5:
                raise SensorError("继电器异常响应长度错误")
            raise SensorError("继电器读取异常码 0x%02X" % reply[2])
        if len(reply) != 6 or reply[1] != 1 or reply[2] != 1 or reply[3] & 0xF0:
            raise SensorError("四路线圈响应格式或高位数据错误")
        return tuple(bool(reply[3] & (1 << index)) for index in range(4))

    def read_holding(self, address, count=1):
        request = struct.pack(">BBHH", self.config.slave, 3, address, count)
        reply = self.transport.exchange(frame(request), 3)
        return decode_reply(reply, self.config.slave, 3, count=count)

    def read_inputs(self):
        """Read X1..X4 via four input registers (function 04)."""
        request = struct.pack(">BBHH", self.config.slave, 4, 0, 4)
        reply = self.transport.exchange(frame(request), 4)
        values = decode_reply(reply, self.config.slave, 4, count=4)
        if any(value not in (0, 1) for value in values):
            raise SensorError("四路输入状态必须为 0 或 1")
        return tuple(bool(value) for value in values)

    def read_identity(self):
        address, baud_code = self.read_holding(0x0032, 2)
        modes = self.read_holding(0x0096, 4)
        return {"address_register": address, "baud_code": baud_code,
                "baud_register": BAUD_CODES.get(baud_code), "modes": tuple(modes)}

    def set_channel(self, channel, enabled):
        """Write one coil and verify its reported state."""
        if not 1 <= channel <= 4 or type(enabled) is not bool:
            raise SensorError("继电器通道必须为 1～4，状态必须为布尔值")
        request = struct.pack(">BBHH", self.config.slave, 5, channel - 1,
                              0xFF00 if enabled else 0)
        reply = self.transport.exchange(frame(request), 5)
        if len(reply) < 5 or crc16(reply[:-2]) != int.from_bytes(reply[-2:], "little"):
            raise SensorError("继电器写入响应长度或 CRC 错误")
        if reply[0] == self.config.slave and reply[1] == 0x85 and len(reply) == 5:
            raise SensorError("继电器写入异常码 0x%02X" % reply[2])
        if len(reply) != 8 or reply[:-2] != request:
            raise SensorError("继电器写入回显不匹配")
        actual = self.read_coils()[channel - 1]
        if actual != enabled:
            raise SensorError("继电器通道 %d 写后状态不符" % channel)
