#!/usr/bin/env python3
# 功能与用途：项目吸盘手动控制统一入口，加载按ID操作的独立吸盘客户端。
"""Unified manual entry; the original run.sh remains an upstream test tool."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent/'src'))
from suction_app.manual import main

if __name__ == '__main__':
    raise SystemExit(main())
