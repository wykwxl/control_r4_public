# 功能与用途：将终端输出同步保存为逐次命令运行日志，便于追踪吸盘试验。
"""Duplicate terminal output into a per-command runtime log."""
import sys


class Tee:
    def __init__(self, terminal, log_file):
        self.terminal = terminal
        self.log_file = log_file

    def write(self, value):
        self.terminal.write(value)
        self.log_file.write(value)
        self.log_file.flush()
        return len(value)

    def flush(self):
        self.terminal.flush()
        self.log_file.flush()

    def isatty(self):
        return self.terminal.isatty()


class RuntimeLog:
    def __init__(self, path):
        self.path = path
        self.handle = None
        self.old_out = self.old_err = None

    def __enter__(self):
        self.handle = self.path.open("x", encoding="utf-8", buffering=1)
        self.old_out, self.old_err = sys.stdout, sys.stderr
        sys.stdout = Tee(self.old_out, self.handle)
        sys.stderr = Tee(self.old_err, self.handle)
        print("运行日志: " + str(self.path.resolve()))
        return self

    def __exit__(self, exc_type, exc, traceback):
        sys.stdout, sys.stderr = self.old_out, self.old_err
        self.handle.close()
