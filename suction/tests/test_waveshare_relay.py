# 功能与用途：自动化回归：检查吸盘的微雪八路继电器Modbus读写及回读协议，用于板端或隔离测试环境中的功能验证。
"""Read-only eight-channel Waveshare Modbus protocol checks."""
import struct
import contextlib
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from suction_app.cli import main
from suction_app.protocol import crc16, frame
from suction_app.relay import RelayConfig
from suction_app.waveshare_relay import WaveshareEightRelay, WaveshareEightRelayProbe


class ReadOnlyPeer:
    def __init__(self):
        self.requests = []
        self.bits = 0x41

    def exchange(self, request, function):
        self.requests.append(request)
        if crc16(request) != 0:
            raise AssertionError("bad CRC")
        slave, code, address, count = struct.unpack(">BBHH", request[:-2])
        if (slave, code) != (1, function):
            raise AssertionError("wrong station or function")
        if code == 1:
            if (address, count) != (0, 8):
                raise AssertionError("must read all eight channels")
            return frame(bytes((1, 1, 1, self.bits)))
        if code == 5:
            if count == 0xFF00:
                self.bits |= 1 << address
            else:
                self.bits &= ~(1 << address)
            return request
        registers = {0x4000: 1, 0x2000: 1, 0x8000: 300}
        return frame(bytes((1, 3, 2)) + struct.pack(">H", registers[address]))


class WaveshareReadOnlyTests(unittest.TestCase):
    def test_eight_coils_and_v3_identity_match_official_map(self):
        config = RelayConfig.from_dict({
            "port": "/dev/ttyS3", "baud": 9600, "slave": 1,
            "timeout_seconds": 1, "channels": 8})
        peer = ReadOnlyPeer()
        relay = WaveshareEightRelayProbe(peer, config)
        self.assertEqual(relay.read_coils(), (True, False, False, False, False, False, True, False))
        self.assertEqual(peer.requests[0], bytes.fromhex("01 01 00 00 00 08 3D CC"))
        self.assertEqual(relay.read_identity(), {"address": 1, "serial": 1, "version": 300, "baud": 9600})
        self.assertTrue(all(request[1] in (1, 3) for request in peer.requests))

    def test_single_channel_write_uses_v3_address_and_readback(self):
        config = RelayConfig.from_dict({
            "port": "/dev/ttyS3", "baud": 9600, "slave": 1,
            "timeout_seconds": 1, "channels": 8})
        peer = ReadOnlyPeer()
        relay = WaveshareEightRelay(peer, config)
        relay.set_channel(5, True)
        self.assertEqual(peer.requests[0], frame(bytes.fromhex("01 05 00 04 FF 00")))
        self.assertTrue(relay.read_coils()[4])
        relay.set_channel(5, False)
        self.assertFalse(relay.read_coils()[4])

    def test_cli_read_only_probe_uses_eight_channel_map(self):
        source = Path(__file__).resolve().parents[1] / "config" / "project.json"
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "config").mkdir()
            (root / "config" / "project.json").write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
            peer = ReadOnlyPeer()
            output = io.StringIO()
            with patch("suction_app.cli.LinuxRS485Transport") as transport, contextlib.redirect_stdout(output):
                transport.return_value.__enter__.return_value = peer
                result = main(["--project-root", str(root), "relay-probe"])
            self.assertEqual(result, 0)
            self.assertIn("CH7: ON", output.getvalue())
            self.assertIn("V3 地址寄存器 0x4000: 1", output.getvalue())
            self.assertTrue(all(request[1] in (1, 3) for request in peer.requests))


if __name__ == "__main__":
    unittest.main()
