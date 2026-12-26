# R4 AntiFold Support V1.1-C轨迹交接

**SIM_ONLY / NOT HARDWARE VALIDATED**

本包用于结构讨论、16轴位置轨迹调用和控制接口协商，不构成直接上机许可。发布标识沿用指定名称`20261027`。权威实现是已验证V1.1-C的Python轨迹类，本包按语法树直接提取其数学实现，未移植另一套C++算法、未优化参数。

## 快速运行

需要Python 3.10～3.12和NumPy；本轮实际验证Python3.12。无C++编译步骤，不需要MuJoCo、WSL、原仓库、IM6014或任何硬件。

```sh
python -m pip install -r requirements.txt
python -B examples/query.py --time 4.2
python -B examples/query.py --phase 1.0
python -B examples/export_csv.py --cycles 8 --output exported_reference.csv
python -B tests/test_trajectory.py
python -B tests/verify_hashes.py
```

导出示例只创建离线CSV，已存在的输出文件不会覆盖。也可从其他工作目录用示例文件的完整路径运行。

```python
from trajectory import PositionTrajectory, JOINT_NAMES
plan = PositionTrajectory()
q_rad = plan.reference(4.2)                    # 16轴模型关节参考，rad
stage = plan.phase(4.2)                       # 纯规划阶段，不判断实际接触
q_rad = plan.reference_at_phase(1.0)           # 稳态周期内1.0s，等价t=12s
q_start = plan.reference_at_phase(1.0, startup=True)  # 起步周期，等价t=4s
params = plan.parameters()                    # 参数副本
```

## 必须正确处理的时间边界

- HOME参考为16个模型关节目标均0rad，t∈[0,3)。这不是电机编码器零位，也不是实机回零流程。
- 起步周期t∈[3,11)，稳态周期从t=11s开始，每8s重复。**首个8秒周期的起终姿态不同，不能将首周期CSV循环重播。**
- `reference(t)`使用持续递增的逻辑时间，保留原始起步到稳态转换。不要在每周期重置t=0。
- `reference_at_phase(p)`默认稳态p∈[0,8]，p=8只用于端点检查，下一周期应从p=0开始；不要连续发送两个相同时间边界。
- 样本时间为k/100s，周期按半开区间执行。[0,67)共有6700个100Hz参考包；CSV额外保留t=67的检查端点，共6701行。对控制方的实时调度、丢包与插补不作实现或保证。

## 16轴、单位与映射

CSV为`time_s`＋16列`*_rad`，单位秒/弧度。顺序始终为FL、FR、RL、RR，每腿J1、J2、J3、J4。完整名称、索引、模型局部转轴及约定见`config/joint_map.json`。

这些是**MuJoCo模型关节坐标**，不是已经校准的物理电机角度。逻辑镜像SIDE=[+1,−1,+1,−1]仅适用于该模型：q1=−SIDE×逻辑T、J2抬腿/支撑偏置乘SIDE；q3=−0.9q1，J4由原函数计算。不能把SIDE直接用作实机驱动方向。电机ID、方向、编码器零位、减速比与机械限位全部标记UNVERIFIED，无默认数值。

## 功能与冻结结果

保留J4空中减少内折、1.2～2.9s落地前调平、支撑J2逻辑−2°、支撑J4协同调平、0.5s PRELOAD。支撑J2在抬腿开始后0.2s达到−2°；FL+RR/FR+RL对角交替，J1前摆40°、J2抬腿35°、周期8s、100Hz目标。

V1.1-C已完成8周期真实MuJoCo动力学：J4参考峰值加速度84.729°/s²，较V1下降49.62%；16次PRELOAD全过程四足Fz≥5N，稳态速度21.973mm/s。累计持续滑移8605腿·ms，基本未改善；承载XY峰值23.158mm。上述结果来自冻结仿真，交接测试未重新运行或调整动力学。

原CAD仍有装配相交，未完成连续全实体间隙认证；真实带载、编码器映射及新碳板质量/惯量均待确认。仿真PD120/2.5和±20Nm不是实机参数。详见`docs/实机对接与限制.md`及完整实验报告。

## 内容与验证

- `trajectory/`：原数学类与位置接口，无通信、使能、回零或控制器。
- `config/`：权威C配置、16轴顺序/单位/镜像、阶段、UNVERIFIED硬件映射。
- `examples/`：打印/离线导出示例。
- `samples/reference_100Hz_rad.csv`：直接由原V1.1-C生成的HOME＋8周期权威样本；不是由提取后的模块自生成再充当对照。
- `tests/`：全部6701个100Hz样本对照、67s的1ms数学网格限位检查、C2/镜像/边界及完整性检查。
- `docs/`：接口、限制、原实验报告及三张主要曲线、轻量结果证据、提取来源与封装验证。
- `SHA256SUMS.txt`：所有载荷文件SHA-256，自身除外；ZIP自身校验值位于ZIP旁的`.sha256`文件。

本包不附GUI、模型和约100MB动力学NPZ。现有GUI依赖原工程的模型/CAD和运行环境，未提供指向原D盘的伪独立启动脚本。原报告中的日志路径只是历史证据说明，不是本包运行依赖。

不得据此执行电机上电、使能、回零或完整40°实机步态。交接前由结构师兄与运动控制同事共同确认接口和实机条件。
