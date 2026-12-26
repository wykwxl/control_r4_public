# log 目录

2026-11-10清理：4份2026-10-30／2026-11-02的历史人工实测记录已移出项目目录，运行目录及本说明保留。归档位于 `C:/Users/Designer_02/.codex/visualizations/2026/11/05/01a1a964-5087-74a3-94ca-c1d41d5324cd/project_cleanup_20261110/removed_cache_and_records.zip`，也保留可直接恢复的 `recoverable_files/control_r4/`。原始文件路径和SHA256见同目录 `cleanup_manifest.json`；`suction/UPSTREAM_SOURCE.json`保留的是原始导入历史，未改写其原始记录哈希。新测试仍按下列规则生成日志。

程序运行时自动维护以下目录：

- `runtime/`：模式修改、恢复和 `l` 气泵循环测试的完整终端输出。循环测试每次运行自动生成一份 `pump-loop_时间戳.log`；普通查询不记录。
- `data/`：压力监控 CSV。
- `backups/`：模式写入和恢复前的传感器配置 JSON。
- `records/control_events.jsonl`：`control` 预览运行时的状态变化和故障；逐次压力采样仅显示在终端。
- `records/actuator_events.jsonl`：每次气泵、排气阀、两路同时通电或回压观察的一条摘要，含压力范围、稳定压力用时或零压用时、判据和关闭结果；连续测试的两阶段记录共享 `cycle_id`。逐次采样默认只显示在终端，未达到的时间指标记为 `null`。
- `records/`：人工整理的实测结论与联调记录。

模式写入与恢复的运行日志、重要监控的 CSV 和配置备份使用时间戳命名，程序以新建方式写入，不覆盖既有文件。普通监控只有加 `--save` 才保存 CSV；任意命令可加全局参数 `--log` 强制记录。
