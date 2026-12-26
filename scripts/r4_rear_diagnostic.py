#!/usr/bin/env python3
"""保留原后腿诊断命令，实际实现集中在 diagnostics 目录。"""
from pathlib import Path
import runpy


if __name__ == '__main__':
    runpy.run_path(str(Path(__file__).resolve().parents[1] / 'diagnostics/r4_rear_diagnostic.py'),
                   run_name='__main__')
