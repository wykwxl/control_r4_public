#!/bin/sh
# 功能与用途：启动原吸盘命令行工具并设置模块搜索路径，用于传感器和继电器维护测试。
set -eu

PROJECT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$PROJECT_DIR"

PYTHON_BIN=${PYTHON_BIN:-python3}
PYTHONPATH="$PROJECT_DIR/src${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONPATH

mkdir -p log/runtime log/data log/backups log/records

if [ "$#" -eq 0 ]; then
    set -- --help
fi

case "$1" in
    gait)
        # Compatibility entry: use the resident integrated backend, not a
        # second serial owner. Other upstream commands retain their old routes.
        exec "$PYTHON_BIN" "$PROJECT_DIR/manual.py" "$@"
        ;;
    test)
        shift
        exec "$PYTHON_BIN" -m unittest discover -s tests -v "$@"
        ;;
    migrate-legacy)
        shift
        exec sh "$PROJECT_DIR/scripts/migrate_legacy.sh" "$PROJECT_DIR" "$@"
        ;;
    *)
        exec "$PYTHON_BIN" -m suction_app --project-root "$PROJECT_DIR" "$@"
        ;;
esac
