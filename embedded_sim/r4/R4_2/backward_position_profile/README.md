# R4 J1 40°＋J4 Hold：Backward V1倒退位置轨迹交接包

**READY_FOR_HARDWARE_INTEGRATION / NOT_HARDWARE_VALIDATED；hardware_validated=false。**

本包仅交付独立C++17轨迹模块和硬件适配接口。Backward V1已完成8周期MuJoCo动力学，尚未实机验证；不提供真实电机通信、使能或自动执行入口。

## 必须先了解的仿真风险

| Backward V1原仿真结果 | 数值 |
|---|---:|
| 稳态倒退速度（有符号X） | 约−25.54 mm/s |
| 倒退步长 | 约178.78 mm/周期（负X） |
| J2峰值仿真力矩 | 约8.534 N·m |
| 运动16轴qacc RMS | 约1100.34 °/s² |
| 承载XY峰值 | 约28.62 mm |
| 持续滑移 | 仍存在；最长约611 ms |

**以上均为仿真结果，不是IM6014实际输出能力、位置跟踪能力或实机安全性的证明。** 原仿真内部自碰撞关闭，仿真PD、力矩限幅和C2输入整形器不能直接视为真实驱动器实现；本包不包含这些动力学组件。完成8周期不意味着可以直接全幅倒退试走。

## 复用及轨迹约定

复用此前实际交付的 `release_packages/R4_J1_40_J4_Hold_Position_V1`。保留相同库名 `r4_position`、命名空间、16轴接口、rad单位、秒时间戳、100Hz逻辑节拍、标定配置格式、状态门禁和Mock框架。原前进包及其ZIP未修改。

- 顺序：FL、FR、RL、RR，每腿J1～J4；完整名称见 `configs/16轴逻辑映射.csv`。逻辑索引不是电机ID。
- 逻辑腿角θ∈[−3°,40°]：稳态摆动40°→−3°，支撑−3°→40°。使用原BackwardPlan，未把前进轨迹简单取负或重新设计时序。
- J2保留原35°抬落腿与时序；J3=−0.9J1，保留左右镜像；FL＋RR与FR＋RL对角交替。
- 四个J4分别持续输出各自HOME初始目标，本模型交叉核对均为0 rad；不是编码器原始值0，也不代表机械锁止。
- 3秒HOME参考＋7秒完整周期，默认8周期，总长59秒；100Hz输出5900帧，逻辑时间0～58.99秒。首周期从HOME进入稳态，不以稳态循环替代。t≥59秒随机读取返回末位参考保持。
- `FrozenConfig.j1_swing_deg=-3`、`j1_support_deg=40`表示倒退的终点角色，字段名称和接口沿用前进包；固定参数校验拒绝任意改幅或改时序，仅保留原2/4/8周期导出约定。

`q_ref/q_target_rad`是按关节名称排序的模型关节参考角；“逻辑轴”指接口顺序。它不同于上述θ，也不同于驱动器编码器坐标。**未经16轴标定，禁止把模型角度直接送入驱动器。** 转换和反馈要求见[中文集成说明](docs/给硬件师兄的集成说明.md)。

## 独立构建及离线检查

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
# 只导出CSV，必须使用不存在的新文件
./build/r4_offline_preview --preview preview_new.csv
```

Windows多配置生成器的可执行文件在 `build/Release/`。本轮已验证WSL Ubuntu-22.04、GCC 11.4、CMake Release；未宣称MSVC验证。独立包构建和运行无需MuJoCo、Python、模型、Eigen或电机SDK。

`Planner`初始化和随机读取、`position_command`的16轴批次、`Session::tick/state/stop`与前进包一致。运行入口仅为离线CSV导出；无参数不会自动START。硬件使用必须由调用方显式完成Calibration、Readiness、初始位对齐和READY/START，模板保持空标定值及verified=0。

`Session::stop`停止后续步态输出并调用 `PositionBackend::stop_requested`；适配层必须执行已验证的受控停止及位置保持。回调本身不保证机器人已经停住，真实急停必须独立。`HOLD_CURRENT`只缓存参考，不自动下发保持或回零。

## 验证与联调

原Backward V1真实源码、原S3表格、原模型及原J4Hold独立生成100Hz参考，5900帧×16轴逐样本比较通过；同时核对原preflight前17秒及已完成8周期动力学日志中的原始q_ref，最大角度差均为0 rad，时间差均为0 s，比较容差均为1e−12。不据此宣称CSV逐字节一致。24组Mock/一致性测试通过，详见[evidence报告](evidence/TRAJECTORY_CONSISTENCY_REPORT.md)。

实机集成先逐轴核对方向、零位、映射及机械空间，确认真实电流、力矩和位置跟踪能力；在可靠吊装及防倾倒保护下，先用硬件方已有诊断程序验证小幅、低速和停止保持，之后才决定是否开放完整倒退周期。不要为了诊断绕过本包门禁或修改冻结轨迹。

请硬件负责人完成[实机联调检查清单](docs/实机联调前检查清单.md)。本轮没有连接真实电机、修改西瓜控制程序、修改冻结前进版本或执行Git提交。
