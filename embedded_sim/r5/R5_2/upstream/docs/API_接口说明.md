# 16轴位置接口

状态：SIM_ONLY / NOT HARDWARE VALIDATED。只计算模型位置参考，不创建时钟、传输线程或硬件连接。

| 接口 | 输入与输出 |
|---|---|
| PositionTrajectory() | 加载本包冻结参数/通道，只有NumPy依赖 |
| reference(t) / sample(t) | 非负有限秒→(16,)模型rad副本 |
| reference_at_phase(p, startup=False) | 0≤p≤8；默认11+p，起步3+p |
| phase(t) | 时间阶段/对角组；不提供实测承载确认 |
| samples_100hz(cycles=2, include_endpoint=True) | HOME＋N个8s周期，(t,q)迭代器 |
| parameters() | 配置副本，hardware_execution_permitted=false |

顺序FL/FR/RL/RR、每腿J1～J4。详见config/joint_map.json与stages.json。qpos7～22、qvel6～21、actuator0～15均为MuJoCo索引，不是硬件ID。轴、符号与零位保留新CAD约定。

支撑J2附加量=0；支撑J4附加动作关闭。摆动J4仍沿用权威避折/调平。准备0.5s只是正常位置保持；不能把phase规划支撑组冒充接触反馈。100Hz为输出取样约定，不代表本库启动实时通信。

起步周期不能重复；稳态从t=11开始。CSV及API端点用于检查，连接相邻周期时采用半开区间避免重复。tests/data/authoritative_reference.npz来自当前V0_1只读实现，用于数值回归；其0～67s覆盖只是数学比较，不是8周期动力学验证。

接入实机之前须另行验证电机映射、方向、编码器零位、机械限位、驱动器限流/扭矩能力、反馈/超时、安全许可、独立急停、载荷和实体碰撞。此包没有上述部署执行功能。
