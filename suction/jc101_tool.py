#!/usr/bin/env python3
# 功能与用途：保留旧JC101工具启动入口，转交原吸盘命令行应用处理。
"""Compatibility entry point. Prefer: sh run.sh <command>."""
from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(PROJECT_ROOT / "src"))

from suction_app.cli import main  # noqa: E402


if __name__ == "__main__":
    raise SystemExit(main(project_root=PROJECT_ROOT))
