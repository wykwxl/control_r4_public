# 冻结前进/后退轨迹一致性与离线测试

交付C++17模块独立编译成功。5900帧×16轴，共94,400个目标角与本轮实际仿真的100Hz原始参考逐样本一致，角度差0 rad、时间差0 s；序号和轴名/顺序一致，CSV字节SHA一致。仿真1kHz数据每10帧的参考已另行逐值核对，非J4参考与原40°一致。

19组相关Mock/门禁测试通过，包括原参考/相位/C2边界、标定缺失拒绝、映射/限位、显式READY/START、超时/通信失败/错轴/异常反馈/STOP，以及新增四个J4保持误差超限FAULT、J4反馈门禁和非法阈值拒绝。Mock反馈为合成回显，不代表实机测试。

详见offline_test_result.json和trajectory_consistency.json。上述证据只覆盖从R4控制器继承的冻结前进/后退参考；R4-1的MuJoCo位置PD、键盘模式与90度转向另由CTest动力学回归验证。包内不含真实IM6014通信，交付状态为SIMULATION_VALIDATED_OFFLINE_ONLY，hardware_validated=false。
