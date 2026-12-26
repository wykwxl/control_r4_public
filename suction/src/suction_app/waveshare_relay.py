# 功能与用途：实现微雪八路Modbus继电器的协议读取、输出写入及写后回读校验。
"""Read-only probe for the Waveshare Modbus RTU Relay V3 eight-channel map."""
import struct

from .protocol import SensorError, crc16, decode_reply, frame


BAUD_CODES = {0: 4800, 1: 9600, 2: 19200, 3: 38400,
              4: 57600, 5: 115200, 6: 128000, 7: 256000}


class WaveshareEightRelayProbe:
    def __init__(self, transport, config):
        if config.channels != 8:
            raise SensorError("微雪八路只读探测要求 channels=8")
        self.transport = transport
        self.config = config

    def read_coils(self):
        request = struct.pack(">BBHH", self.config.slave, 1, 0, 8)
        reply = self.transport.exchange(frame(request), 1)
        if len(reply) < 5 or crc16(reply[:-2]) != int.from_bytes(reply[-2:], "little"):
            raise SensorError("八路线圈响应长度或 CRC 错误")
        if reply[0] != self.config.slave:
            raise SensorError("八路继电器响应站号不匹配")
        if reply[1] == 0x81 and len(reply) == 5:
            raise SensorError("八路继电器读线圈异常码 0x%02X" % reply[2])
        if len(reply) != 6 or reply[1] != 1 or reply[2] != 1:
            raise SensorError("八路线圈响应格式错误")
        return tuple(bool(reply[3] & (1 << index)) for index in range(8))

    def read_identity(self):
        values = {}
        for name, address in (("address", 0x4000), ("serial", 0x2000),
                              ("version", 0x8000)):
            request = struct.pack(">BBHH", self.config.slave, 3, address, 1)
            reply = self.transport.exchange(frame(request), 3)
            values[name] = decode_reply(reply, self.config.slave, 3, count=1)[0]
        values["baud"] = BAUD_CODES.get(values["serial"] & 0xFF)
        return values


class WaveshareEightRelay(WaveshareEightRelayProbe):
    """Single-channel V3 writes with echo and eight-coil readback."""

    def set_channel(self, channel, enabled):
        if type(channel) is not int or not 1 <= channel <= 8 or type(enabled) is not bool:
            raise SensorError("八路继电器通道须为 1～8，状态须为布尔值")
        request = struct.pack(">BBHH", self.config.slave, 5, channel - 1,
                              0xFF00 if enabled else 0)
        reply = self.transport.exchange(frame(request), 5)
        decode_reply(reply, self.config.slave, 5, write_payload=request)
        if self.read_coils()[channel - 1] != enabled:
            raise SensorError("CH%d 写后线圈读回不符" % channel)
