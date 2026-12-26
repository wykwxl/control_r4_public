# V0_1-R4_1 使用说明

**SIM_ONLY / NOT HARDWARE VALIDATED**

本包是R4-1小板机器人16关节位置轨迹规划模块＋真实MuJoCo仿真演示包，可供查看、测试和控制工程接口适配，不是实机步态部署程序。

## 环境与启动

随包提供：轨迹源码、配置、正式torque20 XML/STL、GUI源码、示例、100Hz CSV、测试、报告及SHA清单。**不含Python解释器、NumPy、MuJoCo或GLFW二进制运行库。**

轨迹接口：Python3.10～3.12、NumPy>=1.26且<3。GUI已验证的组合：Windows11、Python3.12、MuJoCo3.1.1、GLFW2.10.0、NumPy1.26.4。依赖文件分别是根目录`requirements.txt`和`demo/requirements.txt`。

在解压目录打开终端，使用已有Python3.12建立环境：

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r demo/requirements.txt
```

然后双击 **启动MuJoCo.bat**。启动器依次使用`R4_VIEWER_PYTHON`指定的解释器、包内`.venv\Scripts\python.exe`、PATH中的`python.exe`。不查找原工程、个人D盘或Codex缓存。若解释器位置不同，可将`R4_VIEWER_PYTHON`设为该Python完整路径；这是外部软件路径，不是工程源码依赖。

默认加载包内正式R4-1 torque20和当前V0_1轨迹，HOME3s＋两个8s周期后暂停。Pause/Continue或F6暂停/继续，Reset/F5重置，Esc退出；左键旋转、滚轮缩放。显示16轴目标/实际、四足Fz、阶段、J4与CAD主板/接触代理倾角。使用真实mj_step积分，没有历史回放。旧R4双窗口对比因不能独立运行而未提供。

## 接口与样本

```python
from trajectory import PositionTrajectory, JOINT_NAMES
traj = PositionTrajectory()
q_rad = traj.reference(5.3)  # 独立查询，返回(16,)副本
q_steady = traj.reference_at_phase(1.0)  # t=12s
```

顺序为FL、FR、RL、RR，每腿J1～J4；名称与MuJoCo qpos/qvel/actuator索引见`config/joint_map.json`。位置为**模型rad**、时间为s，不是编码器位置，仿真索引不是实机电机ID。

保留J1 40°、J2摆动35°、J3=−0.9×J1、对角交替及摆动J4避折和活动段1.2～2.9s调平。支撑J2的−2°补偿和对应额外J4动作均禁用。0.5s准备只是位置保持，不宣称主动载荷转移。模型、时序、PD120/2.5、±20Nm控制限幅及正式内部碰撞配置均未改。

HOME=[0,3)s；起步=[3,11)s；稳态从11s开始，周期8s。**起步周期不可直接循环重播**。`reference_at_phase(..., startup=False)`默认稳态；显式`startup=True`才使用起步周期。100Hz样本包含19s检查端点，拼接执行半开区间时不要重复端点。

```powershell
.\.venv\Scripts\python.exe -B examples/query.py
.\.venv\Scripts\python.exe -B examples/export_csv.py
.\.venv\Scripts\python.exe -B tests/run_tests.py
.\.venv\Scripts\python.exe -B tests/check_model.py
.\.venv\Scripts\python.exe -B tests/verify_hashes.py
```

CSV为`samples/reference_100hz_HOME_startup_steady.csv`，1901行参考数据，首行为列名。轨迹测试不需要MuJoCo；模型检查和GUI需要demo依赖。重新导出的CSV写入`runtime/exports/`，不覆盖随包参考；测试输出在`runtime/tests/`，GUI仅每秒覆盖少量诊断。SHA256SUMS覆盖发行文件，不包含后来产生的runtime及SHA清单自身。包外的`.zip.sha256`校验整个压缩包。

## 交付限制

- 8对CAD装配相交尚待机械确认；所查稀疏姿态不是连续实体安全证明。
- RR脚板CAD倾角约2.572°，与水平碰撞代理有差异。
- 正式模型中RR Link2与底盘代理发生接触；足底仍存在滑移。
- 已完成2周期动力学验证，**未完成8周期正式验收**。
- GUI曾出现一次GLFW原生异常，长期稳定性未验证；一次启动或重启不代表问题解决。
- IM6014真实映射、编码器零位、机械限位、限流、承载和安全保护仍待确认。仿真力矩限制不是电机实际能力。

报告见`docs/V0_1_R4_1_MUJOCO_REPORT.md`，接口见`docs/API_接口说明.md`。本轮独立解压验收结果随ZIP提供为`V0_1-R4_1.validation.json`。无真实电机通信、使能命令、未核实电机ID/零位或实机部署脚本。
