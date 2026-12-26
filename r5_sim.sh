#!/usr/bin/env bash
# 仅分发离线仿真，硬件命令和导出参数不经此入口。
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
exec python3 embedded_sim/r5/free_planner/run.py servo "$@"
