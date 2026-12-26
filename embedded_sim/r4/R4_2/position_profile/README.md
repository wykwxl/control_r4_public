# R4 J1 40° + J4 HOME保持：16轴100Hz位置轨迹

**READY_FOR_HARDWARE_INTEGRATION；hardware_validated=false。** 仅供硬件集成，当前没有真实IM6014通信实现，不是可以直接上电运行的实机程序。

本包复用原C++17位置接口、数学曲线、映射模板和Mock门禁。J1前摆40°、支撑端点3°，J3=-0.90J1（前摆36°），J2保留±35°抬落腿；FL/FR/RL/RR四个J4分别保持原40°规划器HOME起始目标，模型交叉核对后均为0°。镜像、对角分组、7秒周期、3秒HOME参考不变。

逻辑轴序为FL、FR、RL、RR，每腿J1～J4。`q_ref`单位rad；时间戳单位秒。逻辑轴序不等于电机ID顺序。默认生成8周期，100Hz同步输出全部16轴，参考CSV共5900帧（0～58.99秒）。3秒HOME只是数学参考，**不执行自动回零或寻零**。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
# 仅离线导出到不存在的新文件，不连接驱动器
./build/r4_offline_preview --preview preview_new.csv
```

Windows多配置生成器的程序位于 `build/Release/`；软件需C++17，无MuJoCo、Python、模型或电机SDK运行依赖。本轮验证环境为Linux/GCC；未宣称已在MSVC编译。

主要接口为 `r4_mvp::Planner` / `position_command` 和 `r4_position::Session` / `PositionBackend`。示例可执行文件只导出CSV。`PositionBackend`只定义提交和停止请求接口，没有串口、CAN、电机使能、电流控制或运动执行实现。

请先阅读 [中文集成说明](docs/给硬件师兄的集成说明.md) 和 [联调前检查清单](docs/实机联调前检查清单.md)。未标定模板保留空ID、零偏、方向及实际限位，verified=0；不能据仿真关节顺序填写真实ID。配置未完成时READY/START门禁拒绝执行。

J4由真实驱动器的位置控制执行，必须持续读取实际编码器反馈；**J4没有机械锁止**。Session每帧检查四个J4保持误差及反馈时间/顺序，超阈值锁存FAULT并请求停止。5°保持误差是Mock软件示例阈值，硬件师兄必须单独设置并确认，不能视为已验证的安全阈值。

仿真Kp=120/Kd=2.5、±20 N·m和C2因果插补均不代表真实IM6014内部控制。本包保留数学曲线的C2连续性；不附带仿真PD、C2输入整形器或动力学框架，也不保证真实驱动器在100Hz离散位置下具有相同动态响应。

本轮40° J4保持仿真完成8周期，但最长持续滑移约612 ms，承载XY约24.553 mm，J3附近采样CAD间隙没有改善。内部自碰撞关闭，完整实体干涉和连续活动空间未验收，**不得凭仿真完成批准实机运动**。

`evidence/offline_test_result.json`记录相关Mock门禁测试；`evidence/trajectory_consistency.json`记录交付模块独立生成与实际仿真100Hz参考的逐样本对照。Mock回显不是编码器反馈，离线测试不等于硬件验证。
