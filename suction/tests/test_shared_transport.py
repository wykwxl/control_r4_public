# 功能与用途：自动化回归：检查吸盘的共享RS485传输中响应与当前设备请求的匹配，用于板端或隔离测试环境中的功能验证。
"""A shared RS485 port validates each reply against the current request ID."""
import struct
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from suction_app.protocol import frame
from suction_app.transport import LinuxRS485Transport


class SharedTransportTests(unittest.TestCase):
    def test_request_for_second_sensor_accepts_its_reply(self):
        transport = LinuxRS485Transport.__new__(LinuxRS485Transport)
        transport.config = SimpleNamespace(slave=4, baud=19200, timeout=1.0)
        transport.termios = SimpleNamespace(TCIFLUSH=0, tcflush=lambda *_: None)
        transport.fd = 99
        transport.verbose = False
        transport.last_exchange = 0.0
        request = frame(struct.pack(">BBHH", 8, 4, 1, 1))
        reply = frame(bytes.fromhex("08 04 02 00 00"))
        with patch("suction_app.transport.select.select", side_effect=[
                ([], [99], []), ([99], [], [])]), \
                patch("suction_app.transport.os.write", return_value=len(request)), \
                patch("suction_app.transport.os.read", return_value=reply), \
                patch("suction_app.transport.time.sleep"):
            self.assertEqual(transport.exchange(request, 4), reply)


if __name__ == "__main__":
    unittest.main()
