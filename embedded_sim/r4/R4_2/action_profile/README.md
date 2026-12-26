# R4 J1 40° + J4 HOME保持：16轴100Hz位置轨迹

**READY_FOR_HARDWARE_INTEGRATION；hardware_validated=false。** 仅供硬件集成，当前没有真实IM6014通信实现，不是可以直接上电运行的实机程序。

本包复用原C++17位置接口、数学曲线、映射模板和Mock门禁。前进模式为J1前摆40°、支撑端点3°；后退模式复用 `R4_J1_40_J4_Hold_Backward_Position_V1` 的原始 `BackwardPlan`，交换水平通道的摆动/支撑端点角色，而不是简单取负或倒放时间。两种模式均保持J3=-0.90J1、J2±35°抬落腿、J4 HOME、镜像、对角分组、7秒周期和3秒HOME参考。

逻辑轴序为FL、FR、RL、RR，每腿J1～J4。`q_ref`单位rad；时间戳单位秒。逻辑轴序不等于电机ID顺序。默认生成8周期，100Hz同步输出全部16轴，参考CSV共5900帧（0～58.99秒）。3秒HOME只是数学参考，**不执行自动回零或寻零**。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
# 仅离线导出到不存在的新文件，不连接驱动器
./build/r4_offline_preview --preview preview_new.csv
```

Windows多配置生成器的程序位于 `build/Release/`。核心轨迹库只需C++17；键盘可视化程序使用仓库内随附的MuJoCo、GLFW和R4模型。本轮验证环境为Linux/GCC；未宣称已在MSVC编译。

主要接口为 `r4_mvp::Planner` / `position_command`、`r4_mvp::TeleopPlanner` 和 `r4_position::Session` / `PositionBackend`。离线预览程序只导出CSV；键盘可视化程序只驱动MuJoCo，终端Mock程序只提交到Mock。`PositionBackend`只定义提交和停止请求接口，没有串口、CAN、电机使能、电流控制或运动执行实现。

请先阅读 [中文集成说明](docs/给硬件师兄的集成说明.md) 和 [联调前检查清单](docs/实机联调前检查清单.md)。未标定模板保留空ID、零偏、方向及实际限位，verified=0；不能据仿真关节顺序填写真实ID。配置未完成时READY/START门禁拒绝执行。

J4由真实驱动器的位置控制执行，必须持续读取实际编码器反馈；**J4没有机械锁止**。Session每帧检查四个J4保持误差及反馈时间/顺序，超阈值锁存FAULT并请求停止。5°保持误差是Mock软件示例阈值，硬件师兄必须单独设置并确认，不能视为已验证的安全阈值。

键盘可视化恢复使用原来的统一位置PD：`tau = 120*(q_ref-q) - 2.5*dq`，力矩限制为±20 N·m，不使用参考速度项。该设置没有改变100 Hz、16轴位置参考接口，也不代表真实IM6014内部控制。本包保留数学曲线的C2连续性，但不保证真实驱动器在100 Hz离散位置下具有相同动态响应。

本轮40° J4保持仿真完成8周期，但最长持续滑移约612 ms，承载XY约24.553 mm，J3附近采样CAD间隙没有改善。内部自碰撞关闭，完整实体干涉和连续活动空间未验收，**不得凭仿真完成批准实机运动**。

`evidence/offline_test_result.json`记录相关Mock门禁测试；`evidence/trajectory_consistency.json`记录交付模块独立生成与实际仿真100Hz参考的逐样本对照。Mock回显不是编码器反馈，离线测试不等于硬件验证。

## 键盘前进/后退/转向参考

`r4_keyboard_teleop` 会打开MuJoCo窗口，并以100 Hz的16轴逻辑关节参考驱动R4仿真模型：

- `W`：前进
- `S` 或 `X`：后退
- `A`：以当前航向为起点左转90°，完成后自动保持
- `D`：以当前航向为起点右转90°，完成后自动保持
- 空格：保持
- `Q`：退出
- `P`：暂停/继续
- `R`：复位仿真

```sh
./build/r4_keyboard_teleop
# 无图形环境中的模型/控制检查
./build/r4_keyboard_teleop --headless --seconds 75 --mode left --turn-degrees 90 --check-turn
# 后退动力学检查
./build/r4_keyboard_teleop --headless --seconds 28 --mode backward --check-backward
# 原终端Mock及可选参考记录
./build/r4_keyboard_mock --log keyboard_preview.csv
```

程序启动后处于保持状态。`A`/`D`记录按键生效时的实际机身航向，建立相对±90°目标；运动中的模式变更会排队到下一个3.5秒对角步态边界生效，并用静止端点的C2曲线连接前后模式。前进/转向与后退互切时，控制器先用一个3.5秒C2过渡回到HOME，再从目标模式的启动半周期开始，避免突然反向。转向时内侧J1/J3反向踏步、外侧保持前进踏步，形成近似原地旋转；程序在安全步态边界依据MuJoCo实际yaw闭环停止并自动保持。75秒验收的最终航向为左转+90.64°、右转−91.25°，均在目标2°范围内。可用 `--turn-degrees 角度` 设置5°～180°目标。

后退实现与来源包的5900帧、16轴100 Hz参考逐样本比较，最大位置误差为0 rad。原控制器回归中，前进与后退28秒机身X位移分别为+0.390 m和−0.443 m；J1会触及模型的20 N·m力矩限制，前进、后退限幅率约8.8%。上述结果仍只是仿真，不是实机运动能力证明。

可视化程序使用仓库内的 `climb_robot_r4_torque20.xml`，吸盘约束保持关闭；`r4_keyboard_mock` 使用 `MockPositionBackend`。两者都没有串口、CAN、电机使能或真实反馈，**按键不会控制实机**。`TeleopPlanner` 只是可供后续硬件适配器调用的逻辑参考源；在接入真实后端前，仍必须完成标定、反馈监视、急停、支撑与完整实体干涉验证。
