# 功能与用途：自动化回归：检查吸盘的四路继电器Modbus报文及输出回读，用于板端或隔离测试环境中的功能验证。
"""Four-channel relay Modbus frames and readback, without real outputs."""
import struct
import unittest

from suction_app.protocol import SensorError, crc16, frame
from suction_app.relay import FourChannelRelay, RelayConfig


class RelayPeer:
    def __init__(self):
        self.coils = [False] * 4
        self.inputs = [False] * 4
        self.modes = [0] * 4
        self.writes = []
        self.bad_echo = False

    def exchange(self, packet, function):
        if crc16(packet) != 0:
            raise AssertionError("bad request CRC")
        slave, code, address, value = struct.unpack(">BBHH", packet[:-2])
        if (slave, code) != (1, function):
            raise AssertionError("wrong slave/function")
        if code == 1:
            if (address, value) != (0, 4):
                raise AssertionError("wrong coil range")
            bits = sum((1 << i) for i, active in enumerate(self.coils) if active)
            return frame(bytes((1, 1, 1, bits)))
        if code == 3:
            registers = {0x32: 1, 0x33: 4, **{0x96 + i: mode for i, mode in enumerate(self.modes)}}
            values = [registers[address + i] for i in range(value)]
            return frame(bytes((1, 3, value * 2)) + struct.pack(">" + "H" * value, *values))
        if code == 4:
            if (address, value) != (0, 4):
                raise AssertionError("wrong input range")
            values = [int(active) for active in self.inputs]
            return frame(bytes((1, 4, 8)) + struct.pack(">4H", *values))
        if code == 5:
            if address > 3 or value not in (0, 0xFF00):
                raise AssertionError("unexpected coil write")
            self.writes.append(packet)
            self.coils[address] = value == 0xFF00
            if self.bad_echo:
                return frame(bytes((1, 5, 0, 3, 0, 0)))
            return packet
        raise AssertionError("unexpected function")


class RelayTests(unittest.TestCase):
    def setUp(self):
        self.peer = RelayPeer()
        self.config = RelayConfig.from_dict({
            "port": "/dev/ttyS3", "baud": 38400, "slave": 1,
            "timeout_seconds": 1, "channels": 4,
        })
        self.relay = FourChannelRelay(self.peer, self.config)

    def test_read_only_probe_registers(self):
        self.assertEqual(self.relay.read_coils(), (False,) * 4)
        self.peer.inputs[0] = True
        self.assertEqual(self.relay.read_inputs(), (True, False, False, False))
        identity = self.relay.read_identity()
        self.assertEqual(identity["address_register"], 1)
        self.assertEqual(identity["baud_register"], 38400)
        self.assertEqual(identity["modes"], (0, 0, 0, 0))
        self.assertEqual(self.peer.writes, [])

    def test_single_coil_write_and_readback(self):
        self.relay.set_channel(1, True)
        self.assertEqual(self.peer.writes[0], bytes.fromhex("01 05 00 00 FF 00 8C 3A"))
        self.assertEqual(self.relay.read_coils(), (True, False, False, False))
        self.relay.set_channel(1, False)
        self.assertEqual(self.peer.writes[1], bytes.fromhex("01 05 00 00 00 00 CD CA"))
        self.assertFalse(self.relay.read_coils()[0])

    def test_bad_echo_rejected(self):
        self.peer.bad_echo = True
        with self.assertRaises(SensorError):
            self.relay.set_channel(2, True)

if __name__ == "__main__":
    unittest.main()
