# 功能与用途：实现JC-101压力传感器寄存器读取、单位换算和经过校验的配置操作。
"""JC-101 register map and verified operations."""
from decimal import Decimal
import struct
import time

from .protocol import SensorError, decode_reply, frame, signed_u16

MODES = {0: "EASY", 1: "HYS", 2: "WCMP"}
UNITS = {0: "MPa", 1: "kPa", 2: "kgf/cm2", 3: "bar", 4: "psi", 5: "mmHg", 6: "inHg"}
TEST_REGISTERS = (0x10, 0x11, 0x12, 0x13, 0x16)


def kpa_to_raw(text):
    value = Decimal(str(text))
    if not value.is_finite() or not Decimal("-100") <= value <= Decimal("100"):
        raise SensorError("JC-101 测试压力须在 -100～100 kPa 内")
    scaled = value * 10
    if scaled != scaled.to_integral_value():
        raise SensorError("kPa 阈值最多保留一位小数")
    return int(scaled)


def ordered_bounds(old_low, old_high, new_low, new_high):
    if old_low > old_high or new_low > new_high:
        raise SensorError("压力下限不能大于上限")
    if new_low > old_high:
        return [(0x11, new_high), (0x12, new_low)]
    return [(0x12, new_low), (0x11, new_high)]


class JC101Sensor:
    def __init__(self, transport, slave):
        self.transport = transport
        self.slave = slave

    def read(self, address, count=1, function=3):
        payload = struct.pack(">BBHH", self.slave, function, address, count)
        reply = self.transport.exchange(frame(payload), function)
        return decode_reply(reply, self.slave, function, count=count)

    def write_verified(self, address, value):
        payload = struct.pack(">BBHH", self.slave, 6, address, value & 0xFFFF)
        reply = self.transport.exchange(frame(payload), 6)
        decode_reply(reply, self.slave, 6, write_payload=payload)
        time.sleep(0.08)
        actual = self.read(address)[0]
        if actual != value & 0xFFFF:
            raise SensorError("0x%04X 写后读回不符: 0x%04X" % (address, actual))
        print("已验证 0x%04X = %d (0x%04X)" % (address, value, actual))

    def read_config(self):
        return {register: self.read(register)[0] for register in range(0x10, 0x1A)}

    def read_pressure_raw(self):
        return self.read(0x0001, function=4)[0]

    def read_out1(self):
        return self.read(0x001A)[0]

    def apply_test_values(self, current, target):
        steps = ordered_bounds(
            signed_u16(current[0x12]), signed_u16(current[0x11]),
            signed_u16(target[0x12]), signed_u16(target[0x11]),
        )
        steps += [
            (0x10, signed_u16(target[0x10])),
            (0x16, target[0x16]),
            (0x13, target[0x13]),
        ]
        state = dict(current)
        for register, value in steps:
            if state[register] != value & 0xFFFF:
                self.write_verified(register, value)
                state[register] = value & 0xFFFF
