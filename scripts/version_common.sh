#!/usr/bin/env bash
# 功能与用途：设置启动脚本的项目路径与公共变量，并检查所需组件是否存在。
# Common path setup for the independent R4 launcher; no serial access.
set -euo pipefail
IM6014_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "${IM6014_DIR}"
JOBS="${IM6014_JOBS:-4}"
require_component() {
    if [[ ! -f "$1" ]]; then
        echo "Missing required $2 file: $1" >&2
        exit 2
    fi
}
