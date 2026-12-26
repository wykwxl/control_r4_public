# 功能与用途：封装板端Linux RS485独占串口传输、超时处理和收发缓冲。
"""Exclusive Linux serial transport for the TQ3588 RS485 port."""
import os
from pathlib import Path
import select
import struct
import sys
import time

from .protocol import SensorError


class LinuxRS485Transport:
    def __init__(self, config, verbose=False, rs485_rts=None):
        if not sys.platform.startswith("linux"):
            raise SensorError("串口操作须在开发板 Linux 中运行")
        import fcntl
        import termios
        self.fcntl, self.termios = fcntl, termios
        self.config = config
        self.verbose = verbose
        self.rs485_rts = rs485_rts
        self.fd = None
        self.old_attrs = None
        self.old_rs485 = None
        self.last_exchange = 0.0
        self._reject_console()
        try:
            self._open()
        except BaseException:
            self.close()
            raise

    def _reject_console(self):
        name = Path(os.path.realpath(self.config.port)).name
        consoles = []
        cmdline = Path("/proc/cmdline")
        if cmdline.exists():
            consoles += [
                item.split("=", 1)[1].split(",")[0]
                for item in cmdline.read_text(encoding="utf-8", errors="replace").split()
                if item.startswith("console=")
            ]
        active = Path("/sys/class/tty/console/active")
        if active.exists():
            consoles += active.read_text(encoding="utf-8", errors="replace").split()
        if name in consoles or name in ("console", "tty", "ttyFIQ0"):
            raise SensorError("拒绝打开系统控制台: " + self.config.port)

    def _open(self):
        t = self.termios
        f = self.fcntl
        self.fd = os.open(self.config.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        f.flock(self.fd, f.LOCK_EX | f.LOCK_NB)
        f.ioctl(self.fd, t.TIOCEXCL)
        self.old_attrs = t.tcgetattr(self.fd)
        attrs = t.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = t.CS8 | t.CREAD | t.CLOCAL
        attrs[4] = attrs[5] = getattr(t, "B" + str(self.config.baud))
        attrs[6][t.VMIN] = attrs[6][t.VTIME] = 0
        t.tcsetattr(self.fd, t.TCSANOW, attrs)
        try:
            current = f.ioctl(self.fd, 0x542E, bytes(32))  # TIOCGRS485
            print("内核 RS485 flags=0x%X（仅查询）" % struct.unpack("=8I", current)[0], file=sys.stderr)
        except OSError:
            current = None
            print("驱动未提供 RS485 配置查询；继续使用已有硬件/驱动换向", file=sys.stderr)
        if self.rs485_rts:
            if current is None:
                raise SensorError("驱动不支持 RS485 ioctl，不能设置 RTS 换向")
            fields = list(struct.unpack("=8I", current))
            fields[0] = (fields[0] & ~7) | 1 | (2 if self.rs485_rts == "high" else 4)
            self.old_rs485 = current
            f.ioctl(self.fd, 0x542F, struct.pack("=8I", *fields))
            actual = struct.unpack("=8I", f.ioctl(self.fd, 0x542E, bytes(32)))[0]
            if actual & 7 != fields[0] & 7:
                raise SensorError("驱动未接受请求的 RS485 换向设置")

    def close(self):
        if self.fd is None:
            return
        try:
            if self.old_rs485 is not None:
                self.fcntl.ioctl(self.fd, 0x542F, self.old_rs485)
        finally:
            try:
                if self.old_attrs is not None:
                    self.termios.tcsetattr(self.fd, self.termios.TCSANOW, self.old_attrs)
            finally:
                os.close(self.fd)
                self.fd = None

    def exchange(self, request, function):
        gap = max(0.004, 35 / self.config.baud)
        time.sleep(max(0.0, self.last_exchange + gap - time.monotonic()))
        self.termios.tcflush(self.fd, self.termios.TCIFLUSH)
        if self.verbose:
            print("TX " + request.hex(" "), file=sys.stderr)
        deadline = time.monotonic() + self.config.timeout
        remaining = memoryview(request)
        while remaining:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([], [self.fd], [], max(0, left))[1]:
                raise SensorError("发送超时")
            try:
                remaining = remaining[os.write(self.fd, remaining):]
            except BlockingIOError:
                continue
        packet = bytearray()
        try:
            while time.monotonic() < deadline:
                ready = select.select([self.fd], [], [], max(0, deadline - time.monotonic()))[0]
                if not ready:
                    break
                try:
                    part = os.read(self.fd, 256)
                except BlockingIOError:
                    continue
                if not part:
                    continue
                packet.extend(part)
                if len(packet) >= 2 and packet[0] != request[0]:
                    raise SensorError("收到非目标地址/杂讯: " + packet.hex(" "))
                expected = None
                if len(packet) >= 2 and packet[1] & 0x80:
                    expected = 5
                elif len(packet) >= 3 and packet[1] in (1, 2, 3, 4):
                    expected = 5 + packet[2]
                elif len(packet) >= 2 and packet[1] in (5, 6):
                    expected = 8
                if expected and len(packet) >= expected:
                    if len(packet) != expected:
                        raise SensorError("收到额外字节/回显: " + packet.hex(" "))
                    if self.verbose:
                        print("RX " + packet.hex(" "), file=sys.stderr)
                    return bytes(packet)
            raise SensorError("响应超时；已收到: " + (packet.hex(" ") or "无字节"))
        finally:
            self.last_exchange = time.monotonic()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()
