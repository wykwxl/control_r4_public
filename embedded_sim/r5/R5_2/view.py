#!/usr/bin/env python3
# 功能与用途：按显式请求运行R5_2上游模型预览界面，不编译、不控制实机电机。
"""Explicit optional upstream MuJoCo GUI, bound to the shared R5 XML."""
from pathlib import Path
import sys
from adapter import HERE, ROOT, MODEL, identity


def main():
    identity()  # Refuse altered source/assets before importing simulation code.
    sys.path.insert(0,str(HERE/'upstream'))
    try:
        from demo import gui
    except ImportError as error:
        raise RuntimeError('R5_2 GUI需要上游demo/requirements.txt中的NumPy/MuJoCo3.1.1/GLFW；不会自动安装依赖') from error
    gui.MODEL=MODEL
    gui.ROOT=ROOT/'logs/sim/R5_2'
    sys.argv=[sys.argv[0]]
    return gui.main()


if __name__=='__main__':
    try:main()
    except (RuntimeError,OSError,ValueError) as error:
        print('R5_2仿真：'+str(error),file=sys.stderr);sys.exit(1)
