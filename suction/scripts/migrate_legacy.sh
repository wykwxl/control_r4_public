#!/bin/sh
# 功能与用途：将旧版吸盘数据与配置迁移到本项目的预定目录，用于历史安装维护。
set -eu

PROJECT_DIR=${1:-}
if [ -z "$PROJECT_DIR" ] || [ ! -f "$PROJECT_DIR/run.sh" ]; then
    echo "ERROR: 项目目录无效" >&2
    exit 1
fi

BACKUP_DIR="$PROJECT_DIR/log/backups"
DATA_DIR="$PROJECT_DIR/log/data"
mkdir -p "$BACKUP_DIR" "$DATA_DIR"
STAMP=$(date '+%Y%m%d_%H%M%S')
moved=0

move_one() {
    source_file=$1
    destination_dir=$2
    [ -f "$source_file" ] || return 0
    base_name=$(basename "$source_file")
    destination="$destination_dir/legacy_$base_name"
    if [ -e "$destination" ]; then
        destination="$destination_dir/legacy_${STAMP}_$base_name"
    fi
    mv "$source_file" "$destination"
    echo "已迁移: $source_file -> $destination"
    moved=$((moved + 1))
}

move_one "$PROJECT_DIR/original_config.json" "$BACKUP_DIR"
move_one "$PROJECT_DIR/pressure_test.csv" "$DATA_DIR"
move_one "$PROJECT_DIR/hys_weak_test.csv" "$DATA_DIR"
move_one "$PROJECT_DIR/easy_test.csv" "$DATA_DIR"
move_one "$PROJECT_DIR/window_test.csv" "$DATA_DIR"

for source_file in "$PROJECT_DIR"/jc101_backup_*.json; do
    [ -f "$source_file" ] || continue
    move_one "$source_file" "$BACKUP_DIR"
done

if [ "$moved" -eq 0 ]; then
    echo "没有发现需要迁移的旧版 CSV 或 JSON 文件。"
else
    echo "迁移完成，共 $moved 个文件；文件内容未修改。"
fi
