# 功能与用途：实现Modbus RTU组帧、CRC和响应校验，并提供传感器错误类型。
"""Modbus RTU framing and validation."""
import struct


class SensorError(Exception):
    """A validated sensor, protocol, configuration, or transport error."""


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def frame(payload):
    return payload + struct.pack("<H", crc16(payload))


def signed_u16(value):
    return value - 65536 if value & 0x8000 else value


def decode_reply(packet, slave, function, count=None, write_payload=None):
    if len(packet) < 5 or crc16(packet[:-2]) != int.from_bytes(packet[-2:], "little"):
        raise SensorError("响应长度或 CRC 错误: " + packet.hex(" "))
    if packet[0] != slave:
        raise SensorError("响应从站地址不匹配")
    if packet[1] == function | 0x80:
        if len(packet) != 5:
            raise SensorError("异常响应长度错误")
        raise SensorError("Modbus 异常码 0x%02X，功能码 0x%02X" % (packet[2], function))
    if packet[1] != function:
        raise SensorError("响应功能码不匹配: " + packet.hex(" "))
    if function in (3, 4):
        if packet[2] != count * 2 or len(packet) != 5 + count * 2:
            raise SensorError("响应寄存器数量不匹配")
        return list(struct.unpack(">" + "H" * count, packet[3:-2]))
    if function in (5, 6) and packet[:-2] == write_payload:
        return []
    raise SensorError("写入响应未正确回显寄存器和值")
