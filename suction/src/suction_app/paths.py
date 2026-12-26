# 功能与用途：统一吸盘项目、配置、数据记录和日志目录的位置。
"""Stable project and log paths."""
import datetime as dt
from pathlib import Path


class ProjectPaths:
    def __init__(self, root):
        self.root = Path(root).resolve()
        self.log = self.root / "log"
        self.runtime = self.log / "runtime"
        self.data = self.log / "data"
        self.backups = self.log / "backups"
        self.records = self.log / "records"

    def ensure(self):
        for path in (self.runtime, self.data, self.backups, self.records):
            path.mkdir(parents=True, exist_ok=True)

    @staticmethod
    def stamp():
        return dt.datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")

    def unique(self, directory, prefix, suffix):
        return directory / (prefix + "_" + self.stamp() + suffix)
