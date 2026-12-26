# 位置轨迹接口

状态：SIM_ONLY / NOT HARDWARE VALIDATED。只生成规划参考，不包含实际反馈、接触闭环、PD、驱动器协议或电机命令。

| 接口 | 输入与输出 |
|---|---|
| `PositionTrajectory()` | 加载包内冻结配置及原始通道，独立于当前工作目录 |
| `reference(time_s)` | 有限非负逻辑秒→NumPy `(16,)` 数组，模型关节rad；返回副本 |
| `reference_at_phase(phase_s, startup=False)` | [0,8]秒周期相位；默认等价t=11+phase，起步模式等价t=3+phase |
| `phase(time_s)` | HOME/PRELOAD/LIFT_SWING_LOWER、全局半周期号、周期号、组别、局部时间；不提供实际承载确认 |
| `parameters()` | 固定参数副本，硬件执行许可始终false |
| `samples_100hz(cycles=8, include_endpoint=True)` | 迭代(time_s,q_rad)，HOME＋N周期；可排除最后检查端点 |

Python 3.10～3.12、NumPy≥1.26且<3；本包无编译步骤。接入其他工程时，将解压根目录加入Python模块搜索路径或把`trajectory/`、`config/`保持当前相对结构。不要单独搬走一个py文件而丢失数据。

原始S5/S6通道在`trajectory/data/original_channels.json`。其头部7s周期属于未加PRELOAD的原始数学时间基，不是最终C的周期。V1.1-C按每半周期0.5s准备＋3.5s活动映射，最终8s；首周期与稳态使用原实现的不同模板。两份`_source_*.py`类方法由原源码直接提取，改动仅限模块依赖与继承类名，来源哈希和行号见`source_provenance.json`。

阶段以时间预设，PRELOAD不会根据实际Fz自动延长或放行。周期内J2抬起/落下与J1水平段存在原设计的重叠，不应把一个粗阶段标签误当成严格无接触或安全支撑保证。各原始通道时间保存在源数据，重要窗口见`config/stages.json`。

时间零点在HOME参考起始。第一周期不是周期闭环：t=3全零，t=11为稳态起始参考；t=11/19/27等稳态边界一致。接收端必须保留起步状态，不得直接把稳态相位0的角度覆盖到任意实际姿态。

浮点容差：与同输入的原权威实现逐样本比较，容许1e-12rad的数值误差；CSV采用17位有效数字。与冻结动力学记录里的100Hz目标比对时，只比较参考目标，不把实际反馈、控制内部插补值或力矩误当成目标位置。差异及实测软件版本见`封装验证.json`。

100Hz是参考输出约定，不是本包启动一个100Hz实时通信线程。真正控制程序需另行设计反馈、超时、许可、平滑启动/停止和独立急停。原仿真C2执行假设不代表IM6014固件；本包没有把仿真插补、PD或力矩限幅移植成实机实现。
