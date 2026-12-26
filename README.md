# control_r4 使用与维护

**R5 四足机器人**　[Git 协作](#git)　[连续摇杆台架接入](#stick-live)　[连续摇杆模型](#stick-model)　[独立电机方向控制](#motor-only)　[V3 实机接入与板端验收](#free-v3)　[任务选择](#tasks) · [目录速查](#folders) · [测试与诊断](#checks) · [开发交接 · 当前状态](PROJECT_HANDOFF.md#now) · [交接清单](PROJECT_HANDOFF.md#inventory)

板端工程是 `control_r4`，G20 安卓应用在独立的 `Teleoperation/G20Control`。独立实机周期模式沿用单足 V3、双足 V2。单足 V4、双足 V3 的连续摇杆有 8766 模型和 8765 实机台架两个独立入口。本次台架已部署 Final（B4 + Logic3r1），带电验收待完成。

**接手项目时直接打开本目录。** 从 [目录速查](#folders) 查实现，从 [交接范围](#transfer) 核对交付物。维护用的诊断工具在 `diagnostics/`，历史档案在 `archive/`，各模块的回归测试留在对应源码旁。

本项目日常只维护两份说明。本文负责操作与维护，[开发交接](PROJECT_HANDOFF.md#now)汇总当前版本、代码入口和待办。[历史交接](archive/PROJECT_HANDOFF_HISTORY.md)保存历次部署与调参证据。上游目录里的说明随原包保存。遇到差异时，核对对应版本的源码、配置和同一轮日志。

**实机命令只在 TQ3588 的 `/root/control_r4` 执行。** Windows 工作区只做文本、独立标准库数据、AST 和哈希检查，不运行或导入项目，不编译、不运行项目测试或仿真，不启动 Ubuntu/WSL。大型原生 CSV 用有界 PowerShell/.NET 流式读取，不用 Python/Node 整文件加载。

<a id="git"></a>
## Git 协作

**已有旧工作副本时，先单独备份 `runtime/` 再合并。** 旧提交 `608f614` 曾跟踪现场数据，更新到移除这些文件的提交时，Git 可能删除旧副本中的对应文件。旧历史仍含这些数据。限制仓库访问范围，不要在运行中的板端目录直接拉取、清理或镜像覆盖。

| 范围 | 协作方式 |
|---|---|
| 仓库内 | 一起检出源码、测试、模板、模型、`trajectories/` 固定参考、第三方依赖和许可证。修改时保留原始字节与换行，规划缓存按源码摘要识别版本。 |
| 现场单独保管 | `runtime/` 含标定、参数历史和生成的参考缓存。`build/`、日志、密钥、现场归档及更新包也不提交。保护配置另在板端 `/var/lib/im6014-r5/`。不要用模板填充真实标定。 |
| 其他项目 | G20 安卓应用单独维护。板端源码变更和 G20 安装版本分别记录。 |

从新克隆开始，先读[当前状态](PROJECT_HANDOFF.md#now)，按任务新建分支。下面的摇杆逻辑单测在 TQ3588 的独立 Linux 开发副本根目录执行，使用模拟对象，无需实体串口或标定。不要在正在测试的板端工程里执行。

```bash
PYTHONPATH=suction/src:. python3 -B -m unittest discover -s coordination/tests -p 'test_stick*.py'
```

完整的 `test_free_control.py`、`check-baseline` 和 `check-cycles` 依赖核验过的参考缓存，部分 R4 诊断测试还读取 `runtime/R4_1/hardware.conf`。只在具备相应数据的隔离环境验收。合并请求写明变更的模块、实测范围和未验证项，涉及规划或执行的改动附上对应回归结果。部署另走增量核验与回滚流程。

<a id="tasks"></a>
## 按任务查入口

下表用于选档，入口列只列分发名和区分选项。操作前按对应章节核对准备条件、参考缓存、电机与吸盘状态。阶段数按联合任务计，和电机等待点、轨迹帧数分开记录。

| 联合任务 | 入口与区分选项 | 一轮阶段 | 使用说明 |
|---|---|---:|---|
| 单足 · 四腿接力 | `combined` | 18 | [默认逐段放行](#daily)，仅此档可选[自动推进](#auto-relay)，其中 5 段自动、13 段人工 |
| 单足 · 四腿 70° | `combined` ＋ `--lift70` | 18 | [独立 70° 参考](#lift70)，保留单独推身段 |
| 单足 · 四腿 70° PID 采集 | `combined` ＋ `--pid-trial` | 18 | [复用 70° 参考](#pid70)，默认 `three_leg_bias35`，只影响采集任务 |
| 单足 · 70°随腿推进（P003） | `combined` ＋ `--swing-advance` | 14 | [独立规划、缓存和任务增益](#single-swing)，机身随摆腿推进 |
| 双足 · 默认 35°/40° | `combined-biped` | 14 / 26 / 50 | [默认档](#biped)，半周期 3.5 秒 |
| 双足 · 3.5 秒 60°/25° | `combined-biped` ＋ `--lift-angle-deg 60` | 14 / 26 / 50 | [角度对照](#biped)，半周期 3.5 秒 |
| 双足 · G2 4.5 秒 60°/25° | `combined-biped` ＋ `--timing g2` | 14 / 26 / 50 | [原 G2](#g2)，保留第四关节优化，半周期 4.5 秒 |
| 单足 · 自由选腿联合 | `combined-free` ＋ `--keys …` | 14 / 110 | [单条前后 / 转向指令](#free-combined)，[G20 B2](#g20-free) 选择首腿和方向 |

三种双足档均可选 2、4、8 周期。新版电脑网页和 G20 的七个固定任务之外，另列自由选腿联合。V3 是自由任务内的选项，保留原 10° 入口。

<a id="folders"></a>
## 按问题找文件

| 查什么 | 从这里开始 | 继续追踪 |
|---|---|---|
| 命令分发与构建 | [sim.sh](sim.sh)、[scripts/](scripts/) | R5 构建入口在 [embedded_sim/r5/CMakeLists.txt](embedded_sim/r5/CMakeLists.txt)，根 CMake 进入 R4 |
| 网页和 G20 任务、按钮、回执 | [monitoring/catalog.py](monitoring/catalog.py)、[monitoring/static/](monitoring/static/) | `actions.py` 校验请求，`worker.py` 分发任务，`device.py` 负责设备操作。G20 界面在独立 Android 工程 |
| 动作链、步骤和互锁 | [coordination/](coordination/) | `job.py` 管任务，`manual_control.py` 管单足，`biped_control.py` 管双足，`free_plan.py` 处理自由参考 |
| 关节控制、反馈、回零 | [controllers/r5/](controllers/r5/)、[controllers/r4/](controllers/r4/) | R5 服务调用共用 C++ 核心，通信还用 [src/servo_ipc.hpp](src/servo_ipc.hpp) |
| 吸盘、压力和继电器 | [suction/manual.py](suction/manual.py)、[suction/src/suction_app/](suction/src/suction_app/) | `manual_engine.py`、`stage_control.py`、`biped_stage_control.py` 及 [气路策略](suction/config/stage_control.json) |
| 规划、轨迹和模型 | [embedded_sim/r5/](embedded_sim/r5/) | `R5_1`、`single_swing`、`free_planner`、`biped` 分开维护。R5 仍依赖 `embedded_sim/r4/vendor/` |
| 配置、缓存与现场证据 | [config_templates/](config_templates/)、[trajectories/](trajectories/)、现场 `runtime/` | 模板、现场配置、缓存和历史版本分开核对。[日志位置](#logs)按任务区分 |
| 关节和整机诊断 | [diagnostics/](diagnostics/) | 关节释放与锁回、R4 报告和专项诊断。先区分[读日志与实机操作](#checks) |
| 历次部署和验证 | [scripts/deployment/](scripts/deployment/) | 保留分批验证和安装脚本。部分依赖对应版本的包内模块、清单和临时目录，不直接作为日常命令运行 |
| 旧交付和实测记录 | [archive/](archive/) | 仓库仅保留旧清单和历史交接，生成报告与现场日志单独归档 |

<a id="transfer"></a>
### 交接范围

| 接手人需要什么 | 交接时怎样核对 |
|---|---|
| 完整板端源码 | 保留 `sim.sh`、根 CMake、`scripts/`、`diagnostics/`、`controllers/`、`src/`、`coordination/`、`monitoring/`、`suction/` 和 `embedded_sim/`。R4 与 R5 共用底层，保留测试、模型、上游原件、依赖库和许可证 |
| 配置和轨迹 | `config_templates/` 存模板，`trajectories/` 存随代码交付的固定参考。板端实际标定、受保护配置、会话及 `runtime/` 缓存身份要单独核对，禁止用旧快照覆盖现场最新值 |
| 诊断和测试 | 正常的 `bash sim.sh …` 入口不变。两个家族的 `service.py` 与整个 `diagnostics/` 一起交付。测试清单见[软件测试与维护工具](#checks) |
| 项目历史 | `archive/BACKUP_MANIFEST.json` 是早期版本快照。旧生成报告位于 `archive/runtime/`，沿用原目录层级。现场原始数据的交接范围见[档案说明](#field-records) |
| G20 遥操 | 需要维护安卓应用时，另交接 `Teleoperation/G20Control` 及对应安装回执。密钥由现场单独保管，见 [G20 遥操台](#g20) |

完整交接可复制本地工程目录。向已有驱动板更新源码时，先看[部署与维护](#maintenance)。如改用 Git 交接，先核对 [尚未跟踪的文件](PROJECT_HANDOFF.md#inventory)，避免遗漏 P003、PID 采集或诊断模块。

## 章节导航

- **日常使用**　[项目与编号](#project) · [联合测试准备](#daily) · [18 段动作](#sequence) · [停止与恢复](#recovery) · [网页监控](#web) · [G20 遥操](#g20)
- **专项试验**　[15° / 30° 仿真](#r5-servo-sim) · [原自由规划入口](#free-planner) · [自由选腿实机](#free-combined) · [单足 70°](#lift70) · [PID 采集](#pid70) · [P003](#single-swing) · [双足联动](#biped) · [G2](#g2)
- **维护与排查**　[电机、吸盘和独立诊断](#interfaces) · [标定与回退](#calibration) · [控制与放行](#limits) · [部署](#maintenance) · [测试与诊断](#checks) · [日志定位](#logs) · [原始资料](#documents)

<a id="r5-servo-sim"></a>
## 15° / 30° 单足仿真与前进速度对照

V3 的键盘仿真沿用主工程 `embedded_sim/r5/free_planner/`，新旧入口使用同一份规划源码和 `build/R5_free/r5_1_free_sim`。本节仅用于仿真开发。驱动板按 [V3 控制验收](#free-v3) 操作，可跳过本节。

### 原生 Linux 离线验证

使用原生 Linux x86_64 或 aarch64、CMake、C++17、Python 3.10 以上和图形库所需的系统依赖，在包含 `r5_sim.sh` 的主工程根目录操作。Windows 和 WSL 不运行。以下命令均不启停服务、不连接电机或泵阀。

首次或源码变化后显式构建。默认并行数可用 `IM6014_JOBS` 调低。仅生成自由规划仿真和测试程序，程序缺失或身份过期时其他命令会拒绝运行。

```bash
IM6014_JOBS=2 bash r5_sim.sh build
```

无窗口检查模型、静置和连续待机。按仿真时钟先等待 25 秒，执行 W，再等 25 秒执行 S，检查时钟、补偿和落脚保持。应看到 `PASS: continuous idle`。

```bash
bash r5_sim.sh 15 check --speed optimized
```

打开窗口需要 Linux 图形桌面。默认每轮 15°，前进默认 `standard`。窗口和终端会显示档位。只选需要的命令，每次退出后再切换。

```bash
bash r5_sim.sh 15
```

```bash
bash r5_sim.sh 30
```

```bash
bash r5_sim.sh 30 --speed optimized
```

| 操作 | 每轮 15° | 每轮 30° |
|---|---|---|
| W / S | 前进 / 后退各一轮 | 同左 |
| A / D | 左转 / 右转 90°，6 轮 | 左转 / 右转 90°，3 轮 |
| Z / C | 左转 / 右转 30°，2 轮 | 左转 / 右转 30°，1 轮 |
| 1 / 2 / 3 / 4 | 下一指令首腿 FL / FR / RL / RR，仍检查方向许可 | 转向只允许 FL，拒绝右转直接接左转 |
| P、空格、Q、Esc | 状态、暂停或继续、完成当前轮后退出、关闭窗口 | 同左 |

一轮四次摆腿。30° 档在 Servo 参考中对 J1、J5、J9、J13 附加最多 ±4.5° 修正。V3 原始回放显示快转时支撑脚的水平位移增加，不能将平地仿真的接触力和末角当作真实吸盘承载或实测转角。

| 前进选项 | 标准 `standard` | 优化 `optimized` |
|---|---|---|
| 单腿摆动 | 3.25 s | 2.95 s 中段缩时 8%，合计 2.714 s |
| 前进步长 | 140 mm | 未转向时 150 mm，转向后恢复 140 mm |
| 参考速度上限 | 80°/s | 88°/s |
| 起步和落脚 | 保留标准节拍 | 符合条件的左前起步使用 85%、95%、105%、115% 推进分配，按稳定状态确认落脚 |

速度选项只改变前进。新窗口的后退和转向均沿用 V3 节拍。两档在窗口及 Servo 回放中统一使用支撑 60/1.2、摆腿 J2/J6/J10/J14 为 30/0.4、其余 20/0.4。模型坐标下模拟 100 Hz 控制和 1 kHz 动力学，支撑补偿上限 6 N·m、每轴预算 20 N·m。反向摆腿偏置按 0.1 比例及 3 N·m/s 变化率处理，恢复后再确认支撑。参数集中在 `config/v0_r4.hpp`，不读取或改写真实零位、串口、实机 PD 或急停状态。

### 回放和验收

以下两条用相同四轮 W 比较 `replay_time_s`、`base_dx_m`、`average_world_x_m_s`、`max_stance_drift_mm` 及 `max_torque_nm`。回放不含泵阀、压力等待或人工放行时间。

```bash
bash r5_sim.sh 15 replay WWWW --speed standard
```

```bash
bash r5_sim.sh 15 replay WWWW --speed optimized
```

无窗口转向回放。例如以下命令目标为左转 30°，查看 `final_yaw_deg`。

```bash
bash r5_sim.sh 30 replay Z
```

`plan` 仅运行严格规划检查，使用规划器内部 PD。与 Servo 回放分开判读，不能用其中一项通过替代另一项。按键串只接受 WASDZC，显式首腿可追加 `--start-leg FL`。

```bash
bash r5_sim.sh 30 plan A
```

运行全部自由规划测试，预期登记 18 项，包含原有测试、时钟、两档回放、待机和八个独立转向。缺项、失败或超时都要保留回显。

```bash
bash r5_sim.sh test
```

**开发时可选的导出对照。** 在原生 Linux 开发环境核对旧清单和轨迹哈希，在系统临时目录逐项重新导出原 10° 档参考，比较字节后释放临时文件。若出现差异，保留原始记录，单独分析差异。板端读取已登记参考无需重新导出。

```bash
bash r5_sim.sh compare-cache
```

该命令不发布缓存。即使字节相同，也不把旧缓存重新标成新规划器生成。原实机 10° 档继续沿用原有转向、速度和控制参数。

<a id="free-planner"></a>
## 原有 10° 自由规划入口（完整工程）

2026-12-02已从用户提供的`control_keyboard.zip`选择性合入自由规划源码，目录为`embedded_sim/r5/free_planner/`，独立程序为`build/R5_free/r5_1_free_sim`。这一程序只规划和生成参考。板端联合控制通过下节的`combined-free`执行，实际电机与气路仍由现有服务控制。

**2026-12-02 历史回执**　合入 V3 之前，RK3588 完成前后连续仿真、FR 首腿四步和单步，以及左右各 36 次摆腿的 90° 长转，偏航 +89.293° 和 −89.334°。本轮需要重新验证。

本节演示原有规划命令，使用原生 Linux 主工程。不要单独上传 main.cpp。V3 的用法见[双档仿真](#r5-servo-sim)。

1. 显式构建独立仿真目标。预期生成`build/R5_free/r5_1_free_sim`及专项测试程序，不构建或替换`r5ctl`，不启停服务：

```bash
bash sim.sh R5_1 online-build
```

2. 运行 5 项常规检查，包含模型、静态站立、分段控制及参数隔离、前进时钟和 Python 分派。旧版测试结果单独保留。

```bash
bash sim.sh R5_1 online-test
```

3. 只有RK3588已有图形桌面或已建立X11显示转发时才打开键盘仿真。初始等待输入，不自动前进；不会因缺少程序而自动构建或回落调用旧程序。普通SSH终端先用下方无窗口检查；此窗口不是实体机器人键盘控制入口：

```bash
bash sim.sh R5_1 online
```

W／S前进／后退各一轮，每轮四腿；A／D分别排入目标左／右90°，由9个10°子轮构成，共36次摆腿。1／2／3／4选择下一指令首腿：左前／右前／左后／右后；一轮内部仍沿FL→RR→FR→RL循环，选择首腿改变其起点。方向许可保留：前进四腿均可，后退仅RR，左转不接受FR，右转仅FL或RR。Q清空后续队列并在当前整轮完成后停止；Space暂停仿真，Esc关闭窗口，P输出状态。这些仿真排队／停止语义不替换G20现有暂停和一次放行规则。

无图形桌面时，可先检查前后连续子轮：

```bash
bash sim.sh R5_1 online-check --commands forward,backward
```

`online-check`中的每个left／right仅为一个10°子轮，与窗口A／D的90°宏不同。需要完整左右90°验证时，显式追加两项长测试：

```bash
bash sim.sh R5_1 online-test --long-turns
```

原有 10° 模式仍使用 185 mm 足端参考、3.25 s 摆动和 80°/s 限幅。规划器来源身份已更新，九组自由参考按[板端只读步骤](#free-baseline)验证。原导入记录见 `embedded_sim/r5/free_planner/SOURCE_PROVENANCE.json`。

定位右前首腿残差时，在完成上述构建的主工程里运行以下检查。

```bash
./build/R5_free/r5_1_free_sim --check-gait --segmented --cycles 1 --start-leg FR
```

`SEGMENT_PEAK`分别记录摆动腿IK残差、支撑腿IK残差和支撑足位移的最大值，以及对应腿号、阶段和仿真时间。`completed_cycles=1`表示本次只执行一次摆腿。该入口用于核对实物接入前的单步几何条件。

<a id="stick-live"></a>
## G20 连续摇杆 · 无吸盘实机台架接入

单足 V4 和双足 V3 通过 G20 0.3.17 的「控制 → 独立操作 → 连续摇杆 · 无吸盘实机」进入。8765 使用原控制密钥。8766 仍是独立模型，不能控制或急停实机。原单足 V3、双足 V2 周期动作和吸盘联合任务沿用原入口。**实机台架验证前不用于无承托行走、吸附或爬壁。**

### 已部署版本与后续构建

**Final 已在 B3 基础上安装，待带电台架验收。** 板端回传 `FINAL_INSTALL_OK`，更新 11 个文件，4 项配置未变。完整保留 `/root/before-stick-final.mtozvdc3`，其中两套旧构建与源码归档分开存放。部署证据、回滚资料与待验收项见[开发交接](PROJECT_HANDOFF.md#now)。

以下命令用于后续改动涉及构建和回归时。在 TQ3588 项目根目录执行，保持动力隔离、独立承托、四脚脱附、泵阀关闭及电机服务停服。模型依赖构建时路径，按目标目录重建。

```bash
cmake -S embedded_sim/r5 -B build/R5 -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/R5 --target r5ctl r5_stage_pty_motors --parallel 2
IM6014_JOBS=2 bash r5_sim.sh build
cmake --build build/R5_free --target r5_stick_plan r5_stick_model --parallel 2
PYTHONPATH=suction/src:. python3 -B -m unittest discover -s coordination/tests -p test_stick.py -v
PYTHONPATH=suction/src:. python3 -B embedded_sim/r5/R5_1/tests/stick_pty_test.py build/R5/r5ctl embedded_sim/r5/models/climb_robot_r4_1_torque20.xml
```

逐项检查退出码。任一失败停止部署，不清缓存。再核对 `r5ctl capabilities` 中的 `stick_step_revision=1`、监控回归、原参考 9 组和多周期参考 40 组。虚拟串口只检查软件行为，不能证实机械净空、实际承重或停止距离。

### 现场操作边界

1. 仅由现场操作者在独立承托、四脚脱附、活动空间无干涉、泵阀已关、人员远离、硬件急停可用的条件下进行。先用原流程完成电机回零，核实本次 16 轴反馈、无故障、无联合任务、状态 WAIT。气路默认要求手动监测、读回新鲜且八路全关。只有气路已经物理隔离且吸盘服务停服时才允许另加 `--isolated`。
2. G20 0.3.17 直连 `http://板端IP:8765`，载入原控制密钥。展开「控制 → 独立操作 → 连续摇杆 · 无吸盘实机」。选择单足 V4 15° 或 30° 的标准或优化前进档，或双足 V3。G20 只允许吸盘手动监测在线且八路读回全关。保持左杆回中，核实并勾选现场条件，点「开启遥控并进入实机起始姿态」。该按钮会直接建立独占会话，**确认后可立即产生动作**。无需终端启动 motor-stick。单足用 3 秒过渡至低姿态，双足在零位建立支撑。停稳后继续回中，等到「可继续推杆」再推。使用左杆五点校准，原按键映射停用。
3. 上下前后，左右转向。持续推杆逐步重复，转向角为整轮档位。回中只取消下一步，已经受理的一腿或一组继续至落脚和停稳。再推从已停稳的目标姿态续走。首轮从单步回中开始，先看误差、负载和净空，再分开验证持续推杆及换向。
4. 「结束遥控」关闭本次会话，等待板端 `STICK_PARK`，电机仍保持输出。切换档位或结束后重开需重新核对和回零。主动结束、退后台、断链或回执异常后不自动重启。失联无法保证撤力。危险时按现场应急流程处置，回中和结束遥控均不能代替急停。

### 执行和故障核对

- G20 0.3.17 沿用 0.3.16 的长连接，在可信隔离局域网使用。通过 `/api/stick-stream` 校验密钥、监控启动标识、本次电机会话与回零状态后，HTTP Upgrade 将该连接切换为双向 TCP 消息流。握手不会使能电机。连接后还需收到本连接的新回中确认。采样独立于回执，最多一条在途，不积压方向，离开前台或失联不重连、不续跑。原 650 ms 保护保留。监测、软急停、周期控制、联合任务仍走原接口。
- 只读查看 `journalctl -b -u im6014-monitor.service --no-pager | grep STICK_STREAM | tail -30`。状态变化和慢请求会记录档位、阶段、采样序号、落脚序号、等待下一帧的间隔和处理耗时。失联结束与电机 FAULT_HOLD 分别核查，退出不会自动回零或撤力。

- `r5_stick_plan` 仅生成局部参考，单步经过模型检查才发布。正式执行器异步检查身份、角度、首尾连续性、速度和支撑，双足逐样与 28 个分支之一核对。B1 在停稳后开始计算，规划时换向可能重放模型历史。B2 在摆腿期间根据两帧同向输入预算一个候选。只有停稳后的新输入才能选用候选，核验通过后还需新采样放行。改向时等待在算的候选完成，从上一步的模型快照重新计算。首次起步、未命中和核验仍会有等待。该模型不读实机机身姿态或足端接触。
- 首次进入和每次落脚都以 100 Hz 关节反馈、增益、力矩余量、误差、速度及稳定时长判定。单足沿用 90°/s 和抬腿 Kp 30，双足沿用 P002 和 100°/s。停稳后保持双足抬升轴学得的支撑补偿。无全局提速，无泵阀写入。
- 每次只受理一段，必须带上次回包的新凭据和递增序号。超过 650 ms 没有新输入则结束会话。这个时限只用于输入有效性。运动中不排队，下一段要在落脚、规划和核验完成后重新采样。规划拒绝或真实反馈故障时禁止自动续走，核对监控日志、界面提示及 `bash sim.sh R5 hw status`，不要自动重发。
- 沿用原电机 CSV 和会话摘要。核对 `stage_run`、`stage_gate`、`source_index`、`STICK_MOVE`、`STICK_SETTLE` 及 `STICK_PARK`。第 0 段为起始姿态。重点核对右前 J5 的目标与反馈差，以及双足由后退接转向时的前移和净空。

<a id="stick-model"></a>

### G20 连续遥控模型 03（仅仿真，0.3.14）

只在 TQ3588 维护窗口运行。电机停服、机身独立承托、动力隔离，四脚脱附、泵阀关闭。**G20 连接 8766 时无法控制或急停实机**。8765 原监控和原周期模式不变，不要同时操作其他控制端。仅在可信隔离网络临时开放仿真端口。

```bash
cd /root/control_r4
cmake -S embedded_sim/r5/free_planner -B build/R5_free -DCMAKE_BUILD_TYPE=Release
cmake --build build/R5_free --target r5_stick_model --parallel 2
PYTHONPATH=suction/src:. python3 -m unittest discover -s monitoring/tests -p test_stick_model.py -v
bin=build/R5_free/r5_stick_model
test="$PWD/embedded_sim/r5/free_planner/tests/stick_model_test.py"
"$bin" --model-revision
python3 "$test" "$bin"
python3 "$test" "$bin" --wait 200
python3 "$test" "$bin" --wait 790
# 完整换向对照，48 条单足 30° 优化档、标准档 WWDDDD 及 64 条双足三方向序列
python3 "$test" "$bin" --matrix
```

每组检查独立记录。先核对失败项，长等待为专项对照，禁止将失败计作通过。核对旧功能时按下文已有流程构建自由规划器，复核原 9 组和多周期 40 组。勿自动重做缓存。模型联调单独启动。

```bash
PYTHONPATH=suction/src:. python3 -m monitoring.stick_model --host 0.0.0.0
```

在 G20「连接与权限」用 `http://驱动板IP:8766` 和本次**临时密钥**，勿输入实机密钥。选择档位，按「确认开启仿真」，左摇杆回中，等模型准备并确认中位。仅读已有左摇杆五点校准，不需要启用整套物理按键。用屏幕「结束仿真」结束本次模型，重新开始会创建新模型。

- 先推前，左前摆动时改推后，等左前落脚后核对右后起步。持续推杆应逐步继续，回中应完成当前步后保持。再推应保留模型姿态。单足每次一腿，双足每次一组，单足 15°/30° 与双足 30° 为整轮规划档位。优化只用于 W。V4 仿真可验证右转直接接左转。原 V3 的禁止规则继续有效。
- 只保存最新意图。每个落脚边界等待新采样。乱序、重复、其他持有人和旧边界不能发起下一步。板端约 650 ms 未收到新输入即回收模型，断链、退后台后需重新确认。此行为仅对模拟进程有效，不能据此推算实机停止时间。
- `v4-15-standard`、`v4-30-standard` 和对应的 `optimized` 档按已完成的落脚次数和上一方向选腿。单足的支撑补偿削减、J5 过渡及 IK 权重只在新模型启用。双足 `pair-v3` 按 7 种边界姿态和 4 个方向预检 28 条半周期曲线。旧 02 的 `30-standard` 等和 `pair-v2` 保留在模型命令行作对照。8766 只接受新档名。
- 摇杆回中到下一次方向之间冻结仿真时钟。专项测试 `--wait 200` 和 `--wait 790` 则分组额外运行 2 秒、7.9 秒的加载保持，检查再次起步。每个 `@landed` 依次给出步数、仿真毫秒、世界 X/Y（米）、偏航（度）、累计峰值力矩（N·m）、起止最大绝对目标角（度）、16 轴末目标（弧度）、双足本组最长低载毫秒和单足本步右前 J5 摆动峰差（度）。低载指摆腿时计划支撑足仿真受力小于 1 N，专项测试使用随包短等待记录的 3 ms 作对照。这里没有实测接触、吸附和机身姿态，也不导出任何实机轨迹。
- 03r1 单足 V4 的 30° 两档在前进一轮中已经落脚两次、右后腿接手右转时，首轮转向的规划航向修正系数为 1.7。若持续右转到该轮第四次摆动，左前腿的摆动时长为 3.8 秒，比通常多 0.85 秒。中途松杆仍在当前摆动结束后保持。其他档位、实机周期模式、关节 PD 和保护阈值不变。
- 03r2 单足 V4 的 30° 两档在左转两次落脚后转为右转，沿用右前、右后、左前、左后的落脚顺序。该轮摆动脚落点的预瞄系数从 0.50 调到 0.45，机身每步偏航目标仍为 7.5°。`--matrix` 包含优化档 AADDDD，标准档可补测 `printf 'a\na\nd\nd\nd\nd\n' | "$bin" v4-30-standard`，核对六次落脚和末偏航约 −15°。
- 03r1 的双足 V3 专项等待测试在落脚停稳通过后保持 J2、J6、J10、J14 当时的支撑补偿值，其他轴继续学习。仿真和 PD 继续运行，下一步开始前恢复正常学习。每次等待输出的 `hold_min_N_100Hz` 是该段四脚仿真接触力的最低采样值（N）。`low_ms` 仅统计摆动期，不能用于判断等待期间的接触情况。未摆动右前腿时，测试输出的单足 J5 峰差为 `n/a`。
- 结束后退出模型，板端 Ctrl+C 关闭临时服务。在「连接与权限」恢复原 8765 地址，密钥留空先确认只读。端口切换不启动任何服务。

<a id="motor-only"></a>
## 独立电机方向控制 · 单足 V3 与双足 V2

**0.3.12 与右前起步四周期修正**　网页和 G20 的「独立步态 · 仅电机」新增「前进 / 后退周期」，默认 1，可选 2、4。一次确认提交整条轨迹，各周期间不回零。转向始终只执行一次。原有吸盘联合任务保持原操作。

单足 15° / 30° 优化前进、右前起步、连续 4 周期时，仅第 13 次摆腿的中段缩时从 8% 调整至 6%，该次名义摆时从 2.714 s 变为 2.773 s。前三周期、步长、速度限制、PD 和支撑验收条件保持原值。原 0.3.12 的其他 34 组单足多周期参考按旧身份只读复用，双足 4 组沿用原路径。原版 0.3.12 增量包不含此修正，已经修正的板端不要重新覆盖旧包。

| 独立档位 | 可选按键 | 一次确认的运动范围 |
|---|---|---|
| `15-standard` | 1w、2w、3w、4w、4s、1a、3a、1d | W/S 各 1、2、4 周期，A/D 各 6 个 15° 子轮，共 24 次摆腿 |
| `30-standard` | 1w、2w、3w、4w、4s、1a、1d | W/S 各 1、2、4 周期，A/D 各 3 个 30° 子轮，共 12 次摆腿 |
| `15-optimized`、`30-optimized` | 1w、2w、3w、4w | 仅优化前进，1、2、4 周期分别摆腿 4、8、16 次 |
| `pair-v2` | w、s、a、d | W/S 为原 R5_2-1 的 1、2、4 周期，A/D 为 V2 单轮 30° 转向，左 B→A、右 A→B |

W 前进、S 后退、A 左转、D 右转。单足数字 1/2/3/4 依次为左前、右前、左后、右后，每周期从同一指定腿起步。单足转向一次目标 90°，双足一次目标 30°。双足前后每周期交替两组对角腿，1、2、4 周期分别为 1001、1701、3101 帧，转向各 1000 帧。实机无航向反馈。P002 双足保持抬腿 Kp25，V3 任务及其保持期间使用 Kp30。只对 V3 沿用 90°/s 参考验收上限。

**数据对照**　界面显示当前周期、已停稳周期数和上一周期耗时。控制器在起步前的停稳点开始计时，每四次单足摆腿或两次双足对角摆动记一周期，末周期计到结束停稳。耗时包含推进过程的等待。每个完成周期在电机服务日志中记录 `R5_MOTOR_CYCLE`，按运行号和首尾参考帧索引对应原 CSV 的 `stage_run` 和 `source_index`。退出服务时的 `.csv.session.txt` 提供末次任务的周期摘要。CSV 列保持不变。

**行为边界**　每次只接受一个完整动作。控制器逐样执行，在计划支撑边界等待反馈满足停稳、力矩余量、16 轴新鲜反馈和 FOC 条件，再自行进入下一段。无压力建压许可，无泵阀写入。状态不满足时等待或阻止推进，禁止外部 next。保持和结束后不接续新动作，不自动回零。**网络断开后可能继续完成已确认的全部周期。** 监控端状态更新有延迟。必须现场具备急停及独立承托能力。

### 第一步 · 停服核对和增量上传

只在现场已完成动力隔离、独立承托且无在途动作的维护窗口操作。以下为板端 Bash，每条单独执行。任一失败先停下，不通过调低保护阈值解决。先核对六项均 inactive，无独立控制进程。若仅监控仍活动，在确认无任务后按维护流程停监控，再复核。

```bash
systemctl is-active im6014-r4-servo.service im6014-r5-servo.service im6014-suction.service im6014-monitor.service im6014-monitor-control.socket im6014-monitor-control.service
```

```bash
ps -eo pid,ppid,stat,comm,args | grep -E 'control_r4|r5ctl|r4ctl|sim\.sh|suction/manual|coordination/|monitoring/' | grep -v grep
```

仅用于停监控，已停可跳过。

```bash
systemctl stop im6014-monitor.service im6014-monitor-control.socket im6014-monitor-control.service
```

仅适用于已有 0.3.11 板端和上一版独立控制的主工程。把 `R5-G20-0.3.12-board.zip` 上传到 `/root/`，按二进制传输。以下命令在原目录备份和原位更新 18 项。保留 runtime、build、logs、吸盘配置和 /var/lib。文档可另行同步。先确认上面的服务和进程检查均通过。

```bash
cd /root/control_r4
```

核验压缩包、备份原文件并更新，出现任何错误立即停下。保留命令输出的备份路径。

```bash
(
set -eo pipefail
cd /root/control_r4
pkg=/root/R5-G20-0.3.12-board.zip
printf '%s  %s\n' be2cda9c17dec68a7e8276e9e9ca28fee88806d1ea76aac33a747b4bc1a12bf6 "$pkg" | sha256sum -c -
files=(
sim.sh
controllers/r4/main.cpp
controllers/r4/r5_stages.hpp
controllers/r4/r5_biped_stages.hpp
coordination/free_plan.py
coordination/motor_only.py
coordination/tests/test_free_control.py
embedded_sim/r5/free_planner/src/main.cpp
embedded_sim/r5/free_planner/src/free_reference.hpp
embedded_sim/r5/free_planner/SOURCE_PROVENANCE.json
embedded_sim/r5/R5_1/tests/stage_control_test.cpp
embedded_sim/r5/R5_1/tests/turn30_pty_test.py
monitoring/actions.py
monitoring/catalog.py
monitoring/static/app.js
monitoring/static/index.html
monitoring/tests/test_actions.py
monitoring/tests/test_device.py
)
bak=$(mktemp -d /root/g20-before-0312.XXXXXX)
echo "备份 $bak"
tar -cpf "$bak/old.tar" "${files[@]}"
tar -df "$bak/old.tar"
python3 -m zipfile -e "$pkg" .
test "$(sha256sum "${files[@]}" | sha256sum | cut -d' ' -f1)" = 2ec17ba16cb66c38cc84475f5f9dd513f0150542a7e65411911bca52e6d10834
echo "18 项文件校验通过"
)
```

```bash
sha256sum /var/lib/im6014-r5/hardware.conf runtime/R5/hardware.conf runtime/suction/hardware.json suction/config/stage_control.json
```

两份电机配置应与上次现场留档一致（7a15063b…354ca），吸盘配置为 9598dfc5…2c01b、75abb5ee…4f79a。如不一致先查现场差异，不用模板覆盖。

### 第二步 · 编译和无实机动作验证

```bash
IM6014_JOBS=2 bash sim.sh R5 hw build
```

```bash
IM6014_JOBS=2 bash r5_sim.sh build
```

```bash
./build/R5/r5ctl capabilities
```

应有 motor_cycles_revision=1、motor_once_revision=1、turn30_revision=2、free_v3_revision=1、biped_stage_revision=3、启动保护 v3/16 轴、软急停版本 1。

```bash
ctest --test-dir build/R5 -R '^(r5_1_stage_control|r5_1_stage_pty|r5_biped_stage_control|r5_turn30_v2_pty)$' --no-tests=error --output-on-failure
```

要求 4/4 且无跳过。虚拟串口覆盖 V2 人工放行和独立动作、单足 V3 合成参考、双足实际导出器生成的前后轨迹、周期计数、首周期后取消、错误身份和超时。不能据此推定现场运动结果。

**仅使用上方 0.3.12 原增量包时**，在首次运行自由控制测试前执行以下一次性修正。原包中的空缓存测试会读取板端已有的上一版 V3 参考，导致 `test_v3_turn_size_and_distinct_cache` 失败。修正只将该测试隔离到临时目录，保留原断言和所有现场缓存，无需重编。若已同步主工程修正后的测试文件（SHA-256 以 `d10340ca` 开头），跳过此段，直接运行下方测试命令。

```bash
(
set -e
cd /root/control_r4
f=coordination/tests/test_free_control.py
printf '%s  %s\n' 8fee38d582b8369fd109808abaeae5d2f23534149fb2a7f1d4384812d92c7cde "$f" | sha256sum -c -
bak=$(mktemp -d /root/g20-test-0312.XXXXXX)
cp -p "$f" "$bak/"
echo "备份 $bak"
python3 - <<'PY'
from pathlib import Path
from hashlib import sha256
p = Path('coordination/tests/test_free_control.py')
lines = p.read_bytes().splitlines(True)
lines[198:205] = [b"        with tempfile.TemporaryDirectory() as tmp, patch.object(free_plan, 'CACHE', Path(tmp)):\n"] + [b'    '+line for line in lines[198:205]]
data = b''.join(lines)
if sha256(data).hexdigest() != 'd10340ca9108ac34c07f3bad88725cc42771b35558f4af10ced11b77026cb063':
    raise SystemExit('补丁校验失败，未修改')
p.write_bytes(data)
PY
)
```

```bash
PYTHONPATH=suction/src:. python3 -m unittest discover -s coordination/tests -p test_free_control.py -v
```

```bash
bash sim.sh monitor test
```

```bash
bash sim.sh combined-free check-baseline
```

```bash
bash sim.sh turn30-v2 check
```

**从已修过空缓存测试的 0.3.12 升级**　按第一步保持停服、备份下列文件，将 `R5-FR4-r2.zip`（SHA-256 `a33e04a9935b75fb98a29847a5d72572048bb398a21c3d067fbc5db4965c4cf7`）原位合入。使用当前主工程的完整源文件则已包含这项修正。只需重编自由规划器，核验原自由参考 9/9，重跑上述 Python 回归与下列测试。无需重装 G20。

```bash
(
set -eo pipefail
cd /root/control_r4
pkg=/root/R5-FR4-r2.zip
printf '%s  %s\n' a33e04a9935b75fb98a29847a5d72572048bb398a21c3d067fbc5db4965c4cf7 "$pkg" | sha256sum -c -
files=(embedded_sim/r5/free_planner/{src/main.cpp,tests/online_segment_test.cpp,SOURCE_PROVENANCE.json} coordination/{free_plan.py,tests/test_free_control.py} embedded_sim/r5/free_planner/config/v0_r4.hpp)
test "$(sha256sum "${files[@]}" | sha256sum | cut -d' ' -f1)" = 5101f4b888c469a17c0feaba2592f05073987df3ae89908d15a0850a562b8877
bak=$(mktemp -d /root/r5-before-fr4.XXXXXX)
echo "备份 $bak"
tar -cpf "$bak/old.tar" "${files[@]}"
tar -df "$bak/old.tar"
python3 -m zipfile -e "$pkg" .
test "$(sha256sum "${files[@]}" | sha256sum | cut -d' ' -f1)" = cd9afa9afc59217a2a583c58e8b5ec43d3503367ca3b40b3bf99bae946b473b3
IM6014_JOBS=2 bash r5_sim.sh build
ctest --test-dir build/R5_free -R '^r5_free_(online_segment|clock|entry)$' --no-tests=error --output-on-failure
)
```

若其余 38 组已准备，只需单独准备两组并执行下方 `check-cycles`。缺少某个组合时按界面提示单独准备，避免整批在更早的失败项中止。

```bash
bash sim.sh motor-only prepare 15-optimized 2w --cycles 4
```

```bash
bash sim.sh motor-only prepare 30-optimized 2w --cycles 4
```

**首次准备全部 40 组**　保持停服，先准备多周期参考再只读核验。此过程需要规划时间和磁盘空间，不向硬件发动作。兼容的旧版单足单周期和转向参考只读复用，新周期使用独立缓存标识。执行动作时不现场生成参考。

```bash
bash sim.sh motor-only prepare-cycles
```

```bash
bash sim.sh motor-only check-cycles
```

若只验证部分组合，可按需逐项准备与核验，例如单足标准前进两周期。

```bash
bash sim.sh motor-only prepare 15-standard 1w --cycles 2
```

```bash
bash sim.sh motor-only check 15-standard 1w --cycles 2
```

以下两条用于补齐原双足单周期前后参考，已准备可跳过。

```bash
bash sim.sh R5_2-1 hw prepare-gaits --direction forward --cycles 1
```

```bash
bash sim.sh R5_2-1 hw prepare-gaits --direction backward --cycles 1
```

以下为独立入口的只读核对，使用已有参考和原生执行器，无实机动作。按计划核对各项，核对失败不启动对应动作。若仅缺单足某项，按下文 V3 准备指令补齐该组合。

```bash
bash sim.sh motor-only check 15-standard 1w
```

```bash
bash sim.sh motor-only check 15-standard 4s
```

```bash
bash sim.sh motor-only check 15-standard 1a
```

```bash
bash sim.sh motor-only check 15-standard 1d
```

```bash
bash sim.sh motor-only check 15-optimized 1w
```

```bash
bash sim.sh motor-only check 30-standard 1w
```

```bash
bash sim.sh motor-only check 30-standard 4s
```

```bash
bash sim.sh motor-only check 30-standard 1a
```

```bash
bash sim.sh motor-only check 30-standard 1d
```

```bash
bash sim.sh motor-only check 30-optimized 1w
```

```bash
bash sim.sh motor-only check pair-v2 w
```

```bash
bash sim.sh motor-only check pair-v2 s
```

```bash
bash sim.sh motor-only check pair-v2 a
```

```bash
bash sim.sh motor-only check pair-v2 d
```

### 第三步 · 网页与 G20

通过后可仅启动监控和控制套接字，浏览器强制刷新，确认页面显示新版独立步态栏。G20 另行用同签名 `R5-G20-0.3.12-debug.apk` 覆盖升级，保留映射和复位配对，不卸载或清除应用数据。先在按键验证模式下检查摇杆回中、四向、肩键和 PAUSE。电机后台尚未运行或没有报告 `motor_cycles_revision=1` 时，周期选择禁用。

```bash
systemctl start im6014-monitor-control.socket im6014-monitor.service
```

```bash
systemctl is-active im6014-monitor.service im6014-monitor-control.socket
```

网页进入「设备准备与独立试验」，G20 进入「控制 → 独立操作」，展开「独立步态 · 仅电机」。默认按方向选腿，后退用右后，其余左前。肩键 L1/R1/L2/R2 可选单足首腿。选双足后忽略首腿。启用已校准的 G20 物理键后，左摇杆回中再推向目标方向，触屏确认一条动作。独立栏展开时气路拨杆禁用。B2 仍进入自由选腿联合控制。优化档只接受前进。诊断模式下先退出监测档。摇杆回中不停止已经提交的动作。

### 第四步 · 仅限单独批准的独立承托实机验证

**以下启动动作会驱动电机。** 软件验收与现场授权分开。先完成原有机械排查、全轴与急停检查，确认水平独立承托、足端完全脱附、泵阀全 OFF、线束与净空，按原有实机流程确认支持启动、回零已完成、状态 WAIT。不要同时使用多个控制端。未实际确认时留在上一步。系统未实测机身位姿或触地状态。

默认只读取吸盘服务的继电器、分段状态，不建压、不切泵阀。若吸盘硬件已物理隔离且吸盘服务 inactive、MainPID=0、套接字不存在，可在界面明确勾选隔离，终端在 start 命令末尾加 `--isolated`。单纯停服可能保留原泵阀输出。原页面的电机启停和回零仍有气路条件，隔离场景按既有板端电机流程处理。

先查状态。出现错误、断链或回执不清时不要重复发送。

```bash
bash sim.sh motor-only status
```

以下两条为**互相独立的实机示例**，一次只选一条。首条单足标准前进，第二条双足左转。前后默认 1 周期，验证通过后才逐步尝试在前后指令末尾加 `--cycles 2`、`--cycles 4`。核对本次方向、总周期和净空。整条动作结束核对 STAGE_COMPLETE、motion_completed=true、stage_active=false、已停稳周期数、帧数和现场姿态。发下一条动作前按原有流程回零至 WAIT。中途保持会取消全部剩余周期。

```bash
bash sim.sh motor-only start 15-standard 1w --supported-test
```

```bash
bash sim.sh motor-only start pair-v2 a --supported-test
```

中途如需正常取消本轮，G20 PAUSE 或下条命令请求保持当前输出，不卸力。核对 CURRENT_HOLD 和 stage_active=false。保持后不可继续原动作。危险情形按现场急停流程处理。原联合流程沿用 combined-free / combined-biped，V2 原人工转向保留 turn30-v2 子命令及 8 秒人工许可，不得与自动执行混用。

```bash
bash sim.sh motor-only hold
```

<a id="free-combined"></a>
## 自由选腿实机联合控制

板端终端通过 `combined-free` 提交一轮完整的联合任务。`--keys 2w4s` 表示先由右前带队前进一轮，再由右后带队后退一轮，共8次摆腿。`1/2/3/4` 对应左前／右前／左后／右后。W/S各为完整四腿轮，A/D各为9个10°子轮，首腿只作用于该指令的第一个子轮。每轮按所选首腿旋转腿序，维护原有方向许可。每次任务开始前选定整段指令，准备和启动使用同一按键串。

<a id="free-v3"></a>
### V3 自由联合控制接入和验收（上一版，用户确认实机启动前检查通过）

本轮在原 `combined-free` 内新增选择。默认仍为 10°。V3 一次只提交一条 W 前进、S 后退、A 左转或 D 右转，数字 1/2/3/4 依次为左前、右前、左后、右后。A/D 是目标 90°，没有实测航向闭环。V3 每个转向子轮均按选定首腿起步。仅原 10° 支持 `2w4s` 等组合。

| 档位 | 可申请的按键 | 摆腿次数 / 人工放行段数 |
|---|---|---|
| 15° 标准 | 1w、2w、3w、4w、4s、1a、3a、1d | 前后 4 / 14，转向 24 / 74 |
| 30° 标准 | 1w、2w、3w、4w、4s、1a、1d | 前后 4 / 14，转向 12 / 38 |
| 15° 或 30° 优化前进 | 1w、2w、3w、4w | 4 / 14 |

- V3 标准前进规划限速 80°/s。优化前进、后退和转向规划限速 88°/s。仅 V3 的 Python 和原生执行器用 90°/s 验收关节参考速度，并核对角度增量。这个数值不代表反馈速度上限。原自由和 P003 仍为 80°/s。全局上限未调整。30° 导出复用回放的首关节修正，修正后重新求速度并校验。
- V3 仅在任务及保持期间套用抬腿轴 J2/J6/J10/J14 摆动 Kp30。要求支撑 60/1.2、其他摆动 20/0.4、抬腿摆动 Kd0.4、补偿限幅 6 N·m、力矩预算 20 N·m、支撑门开启、J10 试验关闭。沿用原增益混合、承重补偿及急停，不改全局 Kp25，不移植仿真专用的反向偏置处理。切换任务前按原流程恢复至已验证的 HOME/WAIT。
- 沿用电机与吸盘人工联合放行。新轨迹在现有 `runtime/R5_free/stages/` 内按来源、档位、方向和腿序分别保存。不会取相近档或隐式生成。原 9 组保留原身份，上一版板端通过的 9/9 和 8/8 只属于改动前版本。

#### 上传与构建

只在已有维护窗口内操作。先确认机身独立承托、足端脱附、动力隔离、气路处理完成、无任务和写入，保留现场备份。以下第一条只读检查应有六行 inactive；若状态不明或服务仍活动，暂停上传。下列编译、软件测试和轨迹准备均不启动实机动作。

```bash
systemctl is-active im6014-r4-servo.service im6014-r5-servo.service im6014-suction.service im6014-monitor.service im6014-monitor-control.socket im6014-monitor-control.service
```

将本地主工程内以下文件及目录按原路径合并到 TQ3588 的 `/root/control_r4`。保持字节与换行，禁止镜像删除或嵌套目录。板端 `runtime/`、`build/`、`logs/`、`suction/`、`/var/lib/` 和密钥均保留原件。G20 APK 单独更新。

- 根目录的 `sim.sh`、`r5_sim.sh`、`README.md`、`PROJECT_HANDOFF.md`。
- `controllers/r4/` 下的 `control.hpp`、`main.cpp`、`r5_stages.hpp`。R5 共用这部分原生源码。
- `coordination/`、`monitoring/`、`embedded_sim/r5/free_planner/`。
- `embedded_sim/r5/R5_1/tests/stage_control_test.cpp`。

在板端主工程根目录依次执行。任何构建失败、缺项、测试失败或校验拒绝均先停止，保留回显和规划日志。第二条构建共用的离线参考生成器，不启动仿真窗口。

```bash
IM6014_JOBS=2 bash sim.sh R5 hw build
```

```bash
IM6014_JOBS=2 bash sim.sh R5_1 online-build
```

```bash
ctest --test-dir build/R5 -R '^r5_1_stage_(control|pty)$' --no-tests=error --output-on-failure
```

```bash
PYTHONPATH=suction/src:. python3 -m unittest discover -s coordination/tests -p test_free_control.py -v
```

```bash
bash sim.sh monitor test
```

```bash
bash sim.sh combined-free check-baseline
```

应分别看到 2 项 CTest、11 项自由控制测试、监控测试通过及 9/9 原参考通过。无需重新生成旧参考。若已启用软急停，不要为了测试绕过锁定。

#### 首轮只准备 15° 标准档左前起步前进

准备参考会在停服期间运行无窗口规划计算、写入独立缓存并调用 R5 原生校验。无需在板端验证仿真界面。第二条仅读文件和执行器校验结果，预期 4 次摆腿、5 个等待点、14 段，检查 `peak_reference_deg_s` 和 `source_duration_s`。源时长不含人工放行、承重及压力等待。

```bash
bash sim.sh combined-free prepare --turn-profile 15 --speed standard --keys 1w
```

```bash
bash sim.sh combined-free check --turn-profile 15 --speed standard --keys 1w --cache-only
```

按需在停服时用同样两条命令改成 `--speed optimized` 对比优化前进。也可以按档批量准备默认首腿的标准前后左右与优化前进，共五项。加 `--all-starts` 包含该档表内其余许可首腿。批量准备遇到首个失败就停止，已通过的组合仍保留，不允许跳过失败条件。只准备需要的组合。

```bash
bash sim.sh combined-free prepare-v3 --turn-profile 15
```

```bash
bash sim.sh combined-free prepare-v3 --turn-profile 30
```

#### 软件核验通过后才进入现场流程

已安装原服务时，可在维护结束后恢复监控服务和命令套接字，刷新网页。该命令不启动电机或吸盘服务。

```bash
systemctl start im6014-monitor-control.socket im6014-monitor.service
```

按[联合测试准备](#daily)确认现场承托、脱附、八路 OFF、急停、吸盘监测及电机回零条件。电机 service-start 会使能并回零。核实已加载新程序、状态为 WAIT，再进行同选项实时预检。此命令只预检，不发送运动指令。

```bash
bash sim.sh combined-free check --turn-profile 15 --speed standard --keys 1w
```

网页选“单足 · 自由选腿联合”，G20 0.3.9 进入 B2。选相同档位、首腿和方向，实时预检后按原人工方式确认开始，第一段准备姿态也要单独放行。现场只选一个操作端。若走终端，以下命令建立真实任务，Enter 放行会有实际电机或泵阀动作。不要在等待点提前连按。出现异常按[停止与恢复](#recovery)处理。

```bash
bash sim.sh combined-free manual-start --turn-profile 15 --speed standard --keys 1w --supported-test
```

核查联合日志的 `free_variant`、`free_label`、轨迹 SHA、原生 `free_v3_active`、100 Hz 跟踪和压力记录。先看标准前进，再对照优化前进，转向单独验收。未经实测不要推断达到目标航向或速度。

<a id="free-baseline"></a>
### 本次更新后先核对原九组自由控制

在 TQ3588 的 `/root/control_r4` 执行。使用板端现有 `build/R5/r5ctl`，无需构建规划器、打开仿真、启动服务、回零或重新准备轨迹。

```bash
bash sim.sh combined-free check-baseline
```

预期末行含 `9/9`。逐项核对 `1w 2w 3w 4w 4s 1a 3a 1d 2w4s` 的实际读取路径、清单及 CSV 哈希、100 Hz 数据、腿序、速度、支撑和边界，并用执行器的只读 `free-check` 比较行数和等待点。命令不发动作、不写参考。任何一项失败就停在该项，保留回显，不用 `prepare` 掩盖差异。通过仅说明原参考与执行器解析一致，现场就绪和实物运动另验。未登记的 `4a`、`4d` 不包含在内。

`SOURCE_PROVENANCE.json` 的 `free_cache_baseline` 保留原生成器、原适配器、目录及文件摘要。`reader` 登记本次读取代码与规划器的 SHA-256。常规入口优先读取当前身份的目录，存在但损坏时拒绝切换版本。仅当当前目录不存在、原目录存在、请求和读取版本精确匹配时，才用原身份读取对应文件。原参考损坏时连 `prepare` 也拒绝向该目录写入。上述只读核验还要求实际选中全部九组原件。后续修改规划或适配器要复审核对范围，禁止自动刷新登记以跳过差异。

### 首次安装或需要生成其他参考时

已有同版执行器且仅核对原九组时跳过本段。首次安装或执行器源码发生变化时，在维护窗口内按现场要求独立承托，R5 电机服务停止后构建实机执行器。

```bash
bash sim.sh R5 hw build
```

需要生成新参考时，按当前源码构建自由参考生成器。原九组的读取不依赖此程序。

```bash
bash sim.sh R5_1 online-build
```

本次新增的原生分段和虚拟电机／气路回归在板端执行。它们使用测试夹具。

```bash
ctest --test-dir build/R5 -R '^r5_1_stage_control$' --output-on-failure
```

```bash
PYTHONPATH=suction/src:. python3 -m unittest discover -s coordination/tests -p test_free_control.py
```

生成一次所选任务的100Hz参考。`prepare`检查两套程序对腿序、计划支撑、参考连续性和实际等待点的校验结果一致，然后发布独立缓存。

```bash
bash sim.sh combined-free prepare --keys 2w4s
```

现场恢复电机和吸盘服务，确认机身独立承托、足端脱附、八路OFF、电机已回零到`WAIT`后，进行只读实时预检。输出包含所选方向、完整腿序和`起始状态就绪`。

```bash
bash sim.sh combined-free check --keys 2w4s
```

通过后进入联合控制。每次Enter放行屏幕上的当前操作。先到准备姿态并确认四杯吸附，再按所选腿序逐腿排气、确认脱附、连续摆动落脚、确认贴合后重抽。`q`停止推进并保持当前输出。一次任务内的多条方向指令连续接续，落脚和吸盘交接要求一致。续接终端使用 `bash sim.sh combined-free manual`，查看任务使用 `bash sim.sh combined-free status`。

```bash
bash sim.sh combined-free manual-start --keys 2w4s --supported-test
```

<a id="project"></a>
## 项目与编号

16轴IM6014四足机器人，每腿4轴；四路FT4232H USB转RS485、电机4 Mbps/100 Hz；每脚有压力传感器、泵和排气阀。实机执行离线角度/速度CSV，没有实测机身姿态/触地闭环，不运行在线IK或逆动力学。

| 家族/步态 | 用途 | 计数 |
|---|---|---|
| R4_1 | 顺序单腿，原相对J4处理 | `--steps`，默认4次单腿摆动 |
| R4_2 | 对角前进/后退及独立左右转 | `--cycles`，具体动作取既有缓存 |
| R4_2-1 | 独立AntiFold C对角前进 | `--steps`，1～12周期 |
| R5_1 | 模型感知单腿前进/左右转；可选分段前进 | `--steps`，4次为四腿一轮；无单腿后退 |
| R5_2 | 8秒直行AntiFold | `--cycles 1/2/4/6/8/12` |
| R5_2-1 | 7秒前后左右有限动作 | `--cycles 1/2/4/8`；不保证实物转90° |

R4三套共用 `runtime/R4_1/hardware.conf`、`im6014-r4-servo.service`、`build/R4_1/r4ctl`。R5三套共用同一实机配置、`im6014-r5-servo.service`、`build/R5/r5ctl` 和 `/run/im6014-R5.sock`。板端运行一次 `R5 hw protect-config` 后，共用配置从 `/var/lib/im6014-r5/hardware.conf` 读取。两家族不能同时控制机器，不能混用模型、零位或缓存。R5启动显示R5_2-1/WAIT，只表示后台默认配置，不表示正在执行该步态。

| 脚 | 全局关节 | 电机通道/ID | 吸盘ID | 泵/阀通道 | 原生腿号 |
|---|---|---|---:|---|---:|
| 左前FL | J1～J4 | CH1 / 1～4 | 4 | 1 / 5 | 0 |
| 右前FR | J5～J8 | CH2 / 1～4 | 12 | 3 / 7 | 1 |
| 左后RL | J9～J12 | CH3 / 5～8 | 16 | 4 / 8 | 2 |
| 右后RR | J13～J16 | CH4 / 5～8 | 8 | 2 / 6 | 3 |

固定单足接力的前进顺序为**左前→右后→右前→左后**。抬腿第二关节为J2/J6/J10/J14；旋转第一关节为J1/J5/J9/J13。左后第四关节是J12/CH3/电机ID8，其吸盘却是ID16。

电机端口使用配置中的完整 `/dev/serial/by-id/…FTBWMGXF-if00/01/02/03-port0` 映射，不按变化的ttyUSB序号认腿。吸盘当前模板：压力 `/dev/ttyS0`、19200；继电器 `/dev/ttyS3`、9600、地址1、8路、版本300、COM+NO；板端以 `runtime/suction/hardware.json` 实测配置为准。不要复制旧传感器工具中的继电器地址67。

<a id="daily"></a>
## 日常联合测试

前提：水平地面独立承托；脚端实际脱附、泵阀OFF；无活动联合任务；设备/反馈正常；对应分段缓存已准备。`--supported-test`不是无承托行走或吸附承载验收。

**12 月 14 日碰撞后暂缓实机回零。** 本地 R5 已升级为 16 轴启动保护 revision 3。完成[板端软件核验](#r5-j6-startup)和现场机械检查前，不执行下列日常动作。

重新上电、两后台都未启动时，先核对工作目录。

```bash
cd /root/control_r4
```

启动吸盘监测，随后检查四杯反馈和泵阀状态。启动监测本身不自动抽排气。

```bash
bash sim.sh suction service-start
```

```bash
bash sim.sh suction status
```

四杯采样有效、泵阀八路 OFF、无活动气路许可或故障，且已确认机身独立承托、脚端实际脱附及允许回零后，启动电机。**这条命令会使能并自动回零。**

```bash
bash sim.sh R5 hw service-start
```

```bash
bash sim.sh R5 hw status
```

确认回零完成并到达 WAIT。已经健康保持的后台不需要每轮重启。重复执行 service-start 不会重载活动后台或清除故障。

以下以默认四腿接力为例，先做实时预检。其他任务按各自章节使用匹配的参考、参数与预检入口。

```bash
bash sim.sh combined check --steps 4
```

确认起始状态就绪并满足现场条件后，选择终端或界面其中一个入口建立任务。使用终端逐段放行时执行下列命令。

```bash
bash sim.sh combined manual-start --steps 4 --supported-test
```

任务启动后等提示再按一次Enter。第1次Enter执行准备姿态，第2次才开四个泵；完整摆腿内部连续执行，不在空中按键暂停。忙碌时按键不排队，不连按。

<a id="auto-relay"></a>
### 默认四腿接力自动推进

在「单足 · 四腿接力」中选择「放行方式 → 自动推进」。机身独立承托、四杯实际脱附、泵阀全 OFF 且电机回零到 WAIT 后，进行实时预检，确认开始本轮。原有 18 段依次执行。板端在原许可就绪后自动放行准备姿态及四次四吸推身，共 5 段。四杯建压前确认贴合，每腿排气、摆腿和重抽前仍按界面提示确认，共 13 段。

自动放行由本轮板端任务执行。客户端断开时，本轮可继续到下一处现场确认。停止推进和故障沿用现有保持、撤销许可及回执流程。日志记录每段由程序或操作者放行，实际脱附和贴合的人工声明仍记录为 `measured=false`。

终端在同一独立承托试验条件下可显式选择此方式。

```bash
bash sim.sh combined manual-start --steps 4 --supported-test --auto-advance
```

同步源码后，在板端运行联合控制和监控的软件回归。

```bash
bash sim.sh combined test
```

```bash
bash sim.sh monitor test
```

确认当前无活动联合任务，再重载监控服务。网页和 G20 依据新板端目录显示该选项。

```bash
systemctl try-restart im6014-monitor-control.service
```

```bash
systemctl restart im6014-monitor.service
```

### 分段缓存

日常不重复build、prepare、zero或长时间静止验证。若明确提示分段缓存缺失/过期，才在电机服务停止的维护窗口执行：

```bash
bash sim.sh R5_1 hw stage prepare --steps 4
bash sim.sh combined check --steps 4 --cache-only
```

缓存准备只生成参考，不发电机动作；cache-only不做实时预检。`geometry=待现场允许位移`表示尚未给出允许值。正式manual-start内仍有起始预检。

<a id="lift70"></a>
### 四腿 70° 轨迹

单足分段前进可用 `--lift70` 选择70°试验档。该档的足端参考为185 mm，标称单腿摆动3.25秒，规划参考速度上限80°/s。原默认档仍使用115 mm、1.25秒和100°/s。试验档沿用当前硬件增益；缓存记录按左前、右后、右前、左后的摆动顺序核对每次第二关节参考峰值。

同步代码并在R5电机后台已停的维护窗口构建后，准备并只读检查试验档：

```bash
bash sim.sh R5 hw build
bash sim.sh R5_1 hw stage prepare --steps 4 --lift70
bash sim.sh combined check --steps 4 --lift70 --cache-only
```

输出包含 `lift_profile: lift70`、四个 `lift_joint_peaks_deg` 和独立的轨迹SHA。以后进行该档实时预检或人工启动时，分别在 `combined check` 或 `combined manual-start` 使用相同的 `--steps` 和 `--lift70`。切回默认档时省略 `--lift70`，按更新后的单足源码身份准备对应的默认缓存。

<a id="pid70"></a>
### 四腿 70° PID 采集

联合菜单中的「单足 · 四腿 70° PID 采集」使用同一份四腿 70° 缓存、腿序、吸盘联锁和 18 段人工放行流程。试验方案随本轮任务选择。板端参数文件和标定沿用 P002 基准。

| 方案 | 本轮调整 |
|---|---|
| 默认 `three_leg_bias35` | 左前 J2、右前 J6、右后 J14 的上摆反向冻结支撑偏置均减弱 35%，三轴减弱量上限各 1.80 N·m。三轴摆动 Kp25、Kd0.4。各自在本腿上摆时生效，参考开始下降即按原变化率恢复，落脚前回到已学习的偏置。保持指令和故障保持沿用当时的偏置。 |
| `baseline` | 复跑基线，使用原 70° 轨迹和板端现用增益及偏置。 |
| `three_leg_bias` | 原三腿对照，J2/J6/J14 分别减弱 25%/25%/35%。J2 上限 1.20 N·m，J6 沿用原 25% 规则，J14 上限 1.80 N·m。 |
| `front_bias75` | 原左右前腿组合对照，各在本腿上摆时减弱 25% 的反向冻结支撑偏置，J2 上限 1.20 N·m。 |
| `j2_bias75` | 左前 J2 的独立偏置对照，正向上摆时减弱 25% 的反向冻结支撑偏置，上限 1.20 N·m。 |
| `j6_bias75` | 右前 J6 的独立偏置对照。只在其上摆和高位时减弱 25% 的反向冻结支撑偏置，沿用原试验的变化率与 Kp25、Kd0.4。 |
| 后备 `j6_kp28` | 需要进行 P 对照时显式选用。仅右前 J6 摆动 Kp 从 25 调到 28，Kd 为 0.4，使用原偏置。 |

同步项目到板端后，确认没有活动联合任务。确认机身独立承托、四脚已脱附、泵阀全 OFF 后，在维护窗口停止仍在运行的 R5 电机后台，然后构建并执行软件回归。

~~~bash
cd /root/control_r4
~~~

~~~bash
bash sim.sh combined status --json
~~~

~~~bash
bash sim.sh R5 hw service-stop
~~~

~~~bash
bash sim.sh R5 hw build
~~~

查看新程序的 PID 试验版本，预期输出 `5`。

~~~bash
./build/R5/r5ctl capabilities | python3 -c 'import json,sys; print(json.load(sys.stdin)["r5_pid70_trial_revision"])'
~~~

~~~bash
ctest --test-dir build/R5 -R '^r5_1_stage_control$' --output-on-failure
~~~

~~~bash
bash sim.sh combined test
~~~

~~~bash
bash sim.sh monitor test
~~~

软件回归通过后，分别重载两个监控服务，使网页和G20 使用新版试验入口。监控服务的入口只处理界面和请求。

~~~bash
systemctl try-restart im6014-monitor-control.service
~~~

~~~bash
systemctl restart im6014-monitor.service
~~~

先核对采集档的缓存身份。若缺少缓存，按上节在电机后台已停的维护窗口准备四腿 70° 缓存。

~~~bash
bash sim.sh combined check --pid-trial --cache-only
~~~

在水平地面独立承托、四脚脱附后，若两个设备服务尚未启动，分别启动吸盘监测和电机回零，等待电机进入 WAIT。健康且已回零的后台可以直接继续。

~~~bash
bash sim.sh suction service-start
~~~

~~~bash
bash sim.sh suction status
~~~

~~~bash
bash sim.sh R5 hw service-start
~~~

~~~bash
bash sim.sh R5 hw status
~~~

确认电机回零到 WAIT、四杯读数有效、八路泵阀 OFF 后执行实时预检。默认试验的回执应包含 `"pid_variant": "three_leg_bias35"` 和 `"live_preflight": "起始状态就绪"`。预检会核对原生三腿 35% 试验支持、J2/J6/J14 三轴的摆动基准增益及 J10 试验状态。

~~~bash
bash sim.sh combined check --pid-trial
~~~

在 G20 的「控制 → 联合任务」选择「单足 · 四腿 70° PID 采集」，点「实时预检」。方案说明可在「诊断维护 → 最近一次返回」查看，预期包含「左前 J2＋右前 J6＋右后 J14 均减弱35%」。预检通过后，在联合任务页按「开始任务」，再用 H 或触屏逐段放行。三项试验随原腿序在各自上摆阶段应用，左后使用基线。通过终端操作时，用下面的命令开始，再用 Enter 逐段放行。

~~~bash
bash sim.sh combined manual-start --pid-trial --supported-test
~~~

需要复测基线时，在恢复至 WAIT 后使用对应方案。

~~~bash
bash sim.sh combined check --pid-trial --pid-variant baseline
~~~

~~~bash
bash sim.sh combined manual-start --pid-trial --pid-variant baseline --supported-test
~~~

需要复测原 25%/25%/35% 三腿组合时，在恢复至 WAIT 后选择对应方案。

~~~bash
bash sim.sh combined check --pid-trial --pid-variant three_leg_bias
~~~

~~~bash
bash sim.sh combined manual-start --pid-trial --pid-variant three_leg_bias --supported-test
~~~

需要复测原左右前腿组合时，在恢复至 WAIT 后选择对应方案。

~~~bash
bash sim.sh combined check --pid-trial --pid-variant front_bias75
~~~

~~~bash
bash sim.sh combined manual-start --pid-trial --pid-variant front_bias75 --supported-test
~~~

单独复测左前偏置时，在恢复至 WAIT 后选择原左前方案。

~~~bash
bash sim.sh combined check --pid-trial --pid-variant j2_bias75
~~~

~~~bash
bash sim.sh combined manual-start --pid-trial --pid-variant j2_bias75 --supported-test
~~~

单独复测右前偏置时，在恢复至 WAIT 后使用原右前方案。

~~~bash
bash sim.sh combined check --pid-trial --pid-variant j6_bias75
~~~

~~~bash
bash sim.sh combined manual-start --pid-trial --pid-variant j6_bias75 --supported-test
~~~

若偏置对照的 J6 高位误差改善不明显，并且需要测试 P 的作用，在恢复至 WAIT 后再单独运行后备档。

~~~bash
bash sim.sh combined check --pid-trial --pid-variant j6_kp28
~~~

~~~bash
bash sim.sh combined manual-start --pid-trial --pid-variant j6_kp28 --supported-test
~~~

本轮结束后导出。本命令默认选最近一次 PID 采集，也支持用 `--job 任务ID` 选指定轮次。

~~~bash
bash sim.sh combined pid-export
~~~

输出的 ZIP 位于 `logs/combined_pid70/`，包含 `motor.csv`、`task.jsonl` 和 `capture.json`。原生 CSV 按任务核对的电机会话、运行号与结束采样截取，保留完整的 16 轴帧。CSV 的 `tau_load_nm` 记录施加的负载偏置。任务记录的 `j2_lift_bias_delta_nm`、`j6_lift_bias_delta_nm`、`j14_lift_bias_delta_nm` 分别记录三个关节在模型坐标下的试验增量。摘要记录本轮方案、轨迹和配置 SHA、末次观察与实际导出采样时刻，以及跳过的残帧数。对照时同时看所选关节的高位误差、回落超调、落脚停稳和力矩余量。

<a id="j10"></a>
### 单足 J10 调参对照

适用于单足分段前进。使用同一套四腿70°轨迹和独立承托姿态。同步源码后，在R5后台已停的维护窗口构建并核对单足分段回归。

```bash
bash sim.sh R5 hw build &&
ctest --test-dir build/R5 -R '^r5_1_stage_control$' --output-on-failure &&
python3 scripts/r5_j10_trial.py kp30
```

`kp30` 只在单足分段的J10摆动增益中把Kp提高到30。做完该轮后恢复 `off` 跨轮复核基准，再单独选 `bias75`。该档使用Kp25，只把左后摆腿向上的反向既有补偿最多减去25%，按原2 N·m/s变化率逐步生效和恢复；下落时开始恢复，故障保持沿用当时已施加的偏置。试验结束选择 `off`。

基准轮单独执行 `python3 scripts/r5_j10_trial.py off`，补偿轮单独执行 `python3 scripts/r5_j10_trial.py bias75`。

每次只选择该轮的一个档位，选择前先在承托维护窗口结束任务并停R5后台。工具校验配置并保存前后配置及SHA，只改变试验选择键。随后走正常启动、实际回零到WAIT和70°实时预检流程。使用原生100 Hz日志比较J10高位角误差、回落超调、预测力矩及落脚停稳。试验只改执行层，继续使用已验证的轨迹缓存。

调参对照使用四腿70°任务中的左后摆腿段。三种参数档复用同一份四腿缓存。

<a id="single-swing"></a>
## 独立P003单足70°随腿推进

2026-12-12按用户授权选择性接入 `control_single_v2(1).zip`。新菜单为「单足 · 70°随腿推进（P003）」，profile为 `r5_single_swing`，任务mode为 `manual_single_swing`。固定左前→右后→右前→左后，每腿在静止边界排气并人工确认实际脱附，再连续抬腿、随腿推进机身、前摆、下降和落脚，随后重新抽气。取消四个独立四吸推身段，整轮14个人工放行步骤、5个电机等待点；终态仍需原生停稳。

独立规划模块为 `embedded_sim/r5/single_swing/`，四份规划源码保持包内原字节，使用同一20N·m R5模型。来源SHA、参数身份、CSV、几何和原生只读检查分别登记。规划保持185mm足端参考、3.25秒摆动、80°/s参考上限、69.5°模型保护峰值、100Hz和55列。普通单足、原70°、自由联合及双足源码、缓存继续保留。

P003只在新任务应用：J2/J6/J10/J14摆动Kp30/Kd0.4，其他轴摆动Kp20/Kd0.4，支撑Kp60/Kd1.2，20N·m预算。包内P003与本地P002控制项只差上述四轴摆动Kp。现场零位、方向、端口及持久硬件配置不被包内文件覆盖；日志分别记录现场配置SHA和P003任务身份。保持/故障保持保留该任务的P003增益，显式回零清档后恢复原任务参数。新任务与三腿35%偏置采集、J10试验及自动推进分开，不能混用选项。

**以下命令逐条在RK3588 `/root/control_r4` 执行。** 仅在维护窗口按核准清单合并变更，保留板端现场配置、日志和缓存。确认无活动联合任务、机身独立承托、四脚已脱附且八路泵阀OFF。

```bash
cd /root/control_r4
```

```bash
bash sim.sh combined status --json
```

```bash
bash sim.sh R5 hw service-stop
```

```bash
bash sim.sh R5 hw build
```

检查独立原生能力，预期输出 `1`。

```bash
./build/R5/r5ctl capabilities | python3 -c 'import json,sys; print(json.load(sys.stdin)["r5_single_swing_revision"])'
```

软件与导出检查均在电机服务已停止时执行。

```bash
ctest --test-dir build/R5 -R '^(r5_1_stage_control|r5_single_swing_(adapter|export))$' --output-on-failure
```

```bash
bash sim.sh combined test
```

```bash
bash sim.sh monitor test
```

显式准备新缓存，只调用独立规划程序和原生只读校验。此命令不启动电机、回零或操作吸盘。新缓存位于 `runtime/R5_single_swing/stages/`，不能使用原70°/PID/free缓存代替。

```bash
bash sim.sh combined prepare --swing-advance
```

```bash
bash sim.sh combined check --swing-advance --cache-only
```

确认输出 `profile=r5_single_swing`、`motor_parameter_profile=P003`、14段及5个边界，然后重载监控服务。

```bash
systemctl try-restart im6014-monitor-control.service
```

```bash
systemctl restart im6014-monitor.service
```

继续在水平地面独立承托、四脚脱附、泵阀OFF的起始状态，启动吸盘监测，再启动电机后台执行实际回零，等待进入已验证的WAIT。

```bash
bash sim.sh suction service-start
```

```bash
bash sim.sh suction status
```

```bash
bash sim.sh R5 hw service-start
```

```bash
bash sim.sh R5 hw status
```

四杯采样有效、八路OFF且电机WAIT后执行实时预检。回执须为「起始状态就绪」，并核对原生兼容P003能力。

```bash
bash sim.sh combined check --swing-advance
```

在网页或 G20 的「控制 → 联合任务」选择「单足 · 70°随腿推进（P003）」。实时预检通过并核对现场条件后开始，使用 H 或触屏逐段放行。该任务沿用 B1 固定动作链，首腿和方向固定。当前安装版本见 [G20 遥操台](#g20)。终端也可启动同一任务，用 Enter 逐段放行。

```bash
bash sim.sh combined manual-start --swing-advance --supported-test
```

重新连接界面使用公共入口。

```bash
bash sim.sh combined manual
```

停止推进会保持电机与泵阀当前输出。

```bash
bash sim.sh combined stop
```

联合记录独立保存在 `logs/combined_single_swing/`，原生100Hz电机记录仍为 `logs/hardware/R5_2-1/run_*.csv`，按任务日志内会话、运行号及轨迹SHA匹配。`combined pid-export`只用于原PID采集，新任务直接下载上述原始记录。末态不自动回零、卸力或排气；下一轮先按既有承托/脱附/OFF/回零至WAIT流程恢复。Windows机器人项目仅完成源码与静态核验，RK3588构建、软件回归、新缓存准备及实物验证待现场执行。

<a id="biped"></a>
## 双足分段与吸盘联动

2026-11-19已整合独立电机入口 `bash sim.sh R5 hw biped` 和双足联合入口 `bash sim.sh combined-biped`。2026-11-20用户板端CTest 21项、吸盘147项及协调器105项均通过。此后60°抬腿试验通过板端预检，取得首个A组的部分实测记录。电机入口只控制电机，电机和吸盘联动由联合入口复用既有后台和监护进程。单足 `R5_1 hw stage` 和 `combined` 使用各自的缓存；双足使用本节终端入口。

来源 `control_v1-1_r4-1.zip`，SHA `82647ac094036e4cc81bf26c35c6ed07be1896bd059562849ca07c3641bbf08e`。13项规划依赖与现有R5_2-1上游完全相同，直接链接当前冻结Planner，不复制模拟电机、旧零位、PTY通信或10 N·m配置。实机继续读取R5共用配置，保留P002增益及20 N·m预算。

A组=左前＋右后（腿0/3，气路ID4/8），B组=右前＋左后（腿1/2，气路ID12/16）。三档均有 3 秒 HOME 参考，只允许 2/4/8 周期。两个 3.5 秒档每周期 7 秒，J4 保持各自模型零位。G2 每周期 9 秒，采用独立的第四关节参考。只在HOME末和完整组落脚末等待，不在空中插入人工暂停。停稳只来自电机反馈，不表示实测触地或承载。

双足默认使用J2抬腿35°、J1摆动40°。指定 `--lift-angle-deg 60` 即选3.5秒半周期的60°/25°档，可显式附加 `--j1-swing-deg 25`。原60°/40°档已合并。60°/25°将J1/J5/J9/J13的摆动端点降至25°，保留对侧支撑3°以及对应第三关节的−0.9倍耦合。参数与周期数须在准备、检查和开始时一致。缓存清单、任务状态和日志记录 `j2_lift_deg`、`j1_swing_deg` 及轨迹SHA。

首次上传后，在机身独立承托、足端已脱附且泵阀OFF的维护窗口停止两后台，构建并执行软件回归，再准备独立缓存（以下测试不使用实物串口）：

```bash
bash sim.sh R5 hw service-stop
bash sim.sh suction service-stop
bash sim.sh R5 hw build
ctest --test-dir build/R5 -R '^r5_(biped_(stage_control|adapter|export)|1_stage_(control|adapter))$' --output-on-failure
PYTHONPATH=suction/src:. python3 -m unittest discover -s suction/tests
PYTHONPATH=suction/src:. python3 -m unittest discover -s coordination/tests
bash sim.sh R5 hw biped prepare --cycles 2
bash sim.sh combined-biped check --cycles 2 --cache-only
bash sim.sh R5 hw biped prepare --cycles 2 --lift-angle-deg 60 --j1-swing-deg 25
bash sim.sh combined-biped check --cycles 2 --lift-angle-deg 60 --j1-swing-deg 25 --cache-only
```

准备只调用已有导出程序，不隐式编译、不发送动作。缓存为 `runtime/R5_biped/stages/`，包含档位、模型/规划器/导出器/适配器/配置哈希、CSV哈希和边界清单。更新导出程序后，只需为实际要使用的组合重新准备缓存。两个 3.5 秒档的 2 周期共 1700 帧，等待点为299、649、999、1349、1699；下一运动源索引分别为300、650、1000、1350，末次保持。

<a id="g2"></a>
**G2 双足时序对照。** `--timing g2` 选择 J2 60°、J1 25° 的 4.5 秒半周期档。它从同周期、已校验的旧 60°/25° 缓存取各组端点，保持 A/B 顺序。半周期内抬升 0–2.0 s、峰值保持 2.0–2.5 s、前摆及对侧推身 1.5–3.0 s、下降 2.5–4.3 s，后续 0.2 s 为计划四腿支撑。G2 另存 `forward_g2_cycles_*.csv`，两周期 2,100 帧，等待点为 299/749/1199/1649/2099。未选择 G2 时沿用原 3.5 秒入口及缓存。

现有 G2 档加入第四关节五次轨迹。J4、J8、J12、J16 的峰值分别为 −6.5°、+8°、−7.5°、+3°，支撑保持角分别为 −3.6°、+4°、−4°、+1.5°。每条腿第一次摆动从零开始，此后从自己的支撑保持角起摆。新版 G2 需要电机后台的双足分段版本至少为 3，并为所用周期重新准备 G2 缓存。

在板端停服的维护窗口构建并进行软件回归。已有同周期 60°/25° 源缓存时可直接准备 G2。需要重建且没有 `build/R5/CMakeCache.txt` 时先配置。

```bash
cmake -S embedded_sim/r5 -B build/R5 -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

再构建对应目标。

```bash
cmake --build build/R5 --target r5ctl r5_biped_stage_control_test -j 4
```

```bash
ctest --test-dir build/R5 -R '^r5_biped_(stage_control|adapter|combined)$' --output-on-failure
```

```bash
bash sim.sh R5 hw biped prepare --cycles 2 --timing g2
```

```bash
bash sim.sh combined-biped check --cycles 2 --timing g2 --cache-only
```

实测 G2 时，按下面的双足吸盘流程完成承托、回零和吸盘准备，在 `combined-biped check` 和 `combined-biped manual-start` 同时加 `--timing g2`。两周期依然是14步，沿用原停稳和吸盘许可。

后续明确做仅电机实物验证时，须独立承托、足端已脱附且泵阀OFF；先正常启动R5并回零到WAIT，再执行：

```bash
bash sim.sh R5 hw biped start --cycles 2 --supported-test
bash sim.sh R5 hw biped status --json
bash sim.sh R5 hw biped next --supported-test
```

start运行到准备姿态末保持；每次next仅放行一个完整对角组，到落脚边界再次保持，2周期需4次next。最后一组也须按现有电机停稳条件收敛，才能从STAGE_WAIT进入STAGE_COMPLETE；超时则STAGE_BLOCKED保持。start/next不生成缓存、不启动后台或回零、不控制吸盘；每次继续绑定后台session/run/gate及双足任务类型，忙碌/未就绪/过期/重复请求不放行。单足和双足的next不能交叉使用，共用底层硬件独占机制。

`biped watch`持续显示，Ctrl+C仅退出显示；`biped hold`取消双足推进并保留当前出力，不能恢复该次任务。正常完成末态持续保持；普通故障保留现有FAULT_HOLD，严重保护仍尝试STOP。全机撤力沿用 `R5 hw service-stop`，须先承托。

**双足吸盘联动**：完成上述维护后，保持机身独立承托、足端脱附且泵阀OFF，显式启动新的吸盘后台和已重编的R5后台，等待电机WAIT：

```bash
bash sim.sh suction service-start
bash sim.sh R5 hw service-start
bash sim.sh combined-biped manual-start --cycles 2 --supported-test
```

试验60°/25°档时，先用 `bash sim.sh combined-biped check --cycles 2 --lift-angle-deg 60 --j1-swing-deg 25` 实时预检，再用 `bash sim.sh combined-biped manual-start --cycles 2 --lift-angle-deg 60 --j1-swing-deg 25 --supported-test` 提交人工任务。保留原生100Hz日志，核对实际抬腿、摆动跟踪、预测力矩余量和落脚贴合。

服务已经健康加载本版本时不重复重启；对活动服务再次service-start不会重载代码。manual-start不编译、生成缓存、启动服务或自动回零；准备姿态也需第一次Enter。支持2/4/8周期，分别14/26/50次Enter，即先准备/四杯抽气，再每组依次排气、完整动作、重抽。第一周期前8步如下，后续周期从A组排气开始重复：

| 步 | 动作 | 人工与反馈条件 |
|---:|---|---|
| 1 | 准备姿态 | 电机已回零，八路OFF |
| 2 | 四杯抽气确认 | 每杯分别用本次输出后的新压力确认 |
| 3 | A组双杯排气 | 人工确认独立承托和B组贴合；B组保持抽气 |
| 4 | A组完整双足动作 | 人工确认A组已脱附；两杯各自排气就绪，电机边界就绪 |
| 5 | A组落脚后双杯重抽 | 人工确认两脚均落脚贴合，电机停稳，B组仍就绪 |
| 6 | B组双杯排气 | 四杯重新吸附确认后才允许；A组保持抽气 |
| 7 | B组完整双足动作 | 人工确认B组已脱附；两杯和电机许可均有效 |
| 8 | B组落脚后双杯重抽 | 人工确认两脚贴合；四杯重新确认后进入下一周期或完成 |

每次Enter的人工声明写入日志，明确标为operator_enter、measured=false；没有把模拟接触/脱附/承载信号当实测。仅独立承托人工试验，不据此认定两杯实际承载验收通过。单足与双足共用硬件独占锁、只允许一个活动联合任务；双足任务及日志以manual_biped、`logs/combined_biped/`标识，旧单足日志保留。切换两套流程前，先结束原任务、取消许可、脱附并OFF、明确回零到WAIT，不自动抢占原任务。

双杯事务仍串行执行，每杯使用自己的输出确认时刻，各自至少2个新采样/0.3秒；首次抽气≤−20kPa、首次排气≥−0.5kPa且至少1.2秒、各自3秒超时。每次组输出写入前复核另一组；部分写入或应答丢失锁存故障、记录已确认杯/八路读回，不重发、不自动全关。沿用现有软吸盘policy，**已确认后的数值压力弹性变化不单独撤销许可**；无效/陈旧数据、输出不符或身份变化仍阻断推进。正常完成电机末态保持、四泵持续ON。规划缓存中的suction_integration=false只说明CSV不包含气路命令，气路由独立联合层协调。

```bash
bash sim.sh combined-biped manual                 # 重连原人工任务
bash sim.sh combined-biped status --json          # 任务末次采样及记录
bash sim.sh combined-biped suction-status --json  # 当前双足气路实时缓存状态
bash sim.sh combined-biped stop                   # 停止推进、尝试冻结电机并撤销本任务气路许可
```

联动期间不混用裸电机next或单足入口。Ctrl+C仅退出显示；界面q等同stop。stop不是卸力或排气，泵阀保持最后输出；故障锁存不自动重试。修复摆放/密封后重测：先独立承托并stop，任务已停止后执行 `combined-biped cancel` 明确取消双足气路许可和当前故障标志（0次输出写入，历史保留在last_fault/日志）；再用现有 `suction vent all`，实际脱附后 `suction off all`。健康电机明确home到WAIT后新建任务；FAULT_HOLD或电机服务已退出时，沿用现有承托后显式service-stop/service-start恢复规则，不从旧步骤续跑。气路独立写命令会取消双足许可，不能用它们绕过活动联合任务。

<a id="sequence"></a>
## 18段动作

| 步 | 动作 | 电机终点/气路 |
|---:|---|---|
| 1 | 准备姿态、初始参考收敛 | gate1，泵阀OFF |
| 2 | 四杯抽气确认 | 四泵ON、四阀OFF |
| 3 | 四吸推身，为左前准备 | gate2 |
| 4 | 左前ID4排气确认 | 其余三脚持续抽气 |
| 5 | 左前连续抬起/前摆/下降/落脚 | gate3，左前仍排气 |
| 6 | 左前重新抽气确认 | 恢复四杯许可 |
| 7 | 四吸推身，为右后准备 | gate4 |
| 8 | 右后ID8排气确认 | 其余三脚持续抽气 |
| 9 | 右后完整摆腿落脚 | gate5 |
| 10 | 右后重新抽气确认 | 恢复四杯许可 |
| 11 | 四吸推身，为右前准备 | gate6 |
| 12 | 右前ID12排气确认 | 其余三脚持续抽气 |
| 13 | 右前完整摆腿落脚 | gate7 |
| 14 | 右前重新抽气确认 | 恢复四杯许可 |
| 15 | 四吸推身，为左后准备 | gate8 |
| 16 | 左后ID16排气确认 | 其余三脚持续抽气 |
| 17 | 左后完整摆腿落脚及末态参考 | STAGE_COMPLETE/gate9 |
| 18 | 左后重新抽气确认 | COMPLETE，末态保持、四泵持续ON |

整轮是9条电机动作和9条气路动作。末态继续保持。单足联合任务通过 `combined manual-start` 或网页联合任务逐段放行。

<a id="recovery"></a>
## 停止、重测与故障恢复

| 操作 | 实际含义 |
|---|---|
| Ctrl+C退出watch/manual、关闭网页 | 退出显示；后台及已接受动作继续 |
| `combined manual` | 重连当前人工任务 |
| `combined stop` 或人工界面q | 取消联合推进，尝试核实电机保持，撤销本任务气路许可；保留泵阀输出 |
| `R5 hw hold` | 保持最近命令姿态；不回零、不自动锁回释放轴 |
| `suction off all` | 停泵、关阀；不保证解除残余吸附 |
| `suction vent all` | 停泵、开阀并持续排气，实际脱附需观察 |
| `suction stage cancel` | 撤销本次分段许可，不自动改变泵阀，不等于清除所有故障 |
| `suction service-stop` | 停吸盘后台，继电器输出不自动切换 |
| `R5 hw service-stop` | 停电机后台并尝试全轴STOP，撤力；失联轴结果不能由软件保证 |

健康完成后的重测，保持独立承托：

```bash
bash sim.sh combined stop
bash sim.sh suction vent all
```

确认实际脱附后：

```bash
bash sim.sh suction off all
bash sim.sh R5 hw home
```

等待WAIT，再建新manual-start任务。对已确认停止的故障任务，`combined stop` 或 `combined-biped stop` 保留原故障记录并返回停止成功。任务结果仍由对应的 `status` 查看，恢复从新任务第一步开始。

**吸盘建压/排气故障锁存**：先停止联合推进，保存日志，处理贴合/泵阀/气管等实际原因。独立承托、脱附/OFF后，若stage仍保留fault，明确 `suction service-stop` 再 `suction service-start`，核对 `suction stage status --json` 后新建任务；只off/vent或对活动服务再次service-start不会清除锁存。不要通过反复重启联合任务自动重试气路。

**电机FAULT_HOLD**：先记录状态、会话、日志和内核事件。当前dt恢复10ms、USB重新枚举或再次service-start都不清锁存。独立承托、排故并完成脱附/OFF后，明确service-stop/start重新回零；不自动重连或续跑。严重保护退出与普通保持要分别按日志处理。

<a id="interfaces"></a>
## 电机、吸盘和独立诊断

R5公共入口：`bash sim.sh R5 hw help/status/watch/logs/validate/home/hold/service-start/service-stop`。`validate`仅读文件、不打开电机串口；`check`发送STOP采编码器；`zero`发送STOP并写零位，绝不能当普通回零命令。

只释放需要手动调整的轴，其他轴继续电机端PD保持：

```bash
bash sim.sh R5 hw release J12
# 手动摆好、静止后：
bash sim.sh R5 hw lock J12
```

可指定多个轴；`lock all`锁回全部已释放轴。release下Kp/Kd/附加力矩为0且清该轴偏置，仍有摩擦和机械约束。lock捕获当前角度，用约1秒恢复刚性，不回旧角度；选中轴速度须≤2°/s。home要求全部锁回完成，诊断后回零才允许正式步态。释放主要承重关节仍须可靠独立承托。

纯电机分段入口（不抽排气、不要求吸盘吸牢）：

```bash
bash sim.sh R5_1 hw stage start --steps 4
bash sim.sh R5_1 hw stage status
bash sim.sh R5_1 hw stage next
bash sim.sh R5_1 hw stage hold
```

仅在合法边界就绪后next；steps4才是四腿一轮。独立连续步态用 `R5_1 hw run/left/right --steps N`、`R5_2 hw run --cycles N`、`R5_2-1 hw run/back/left/right --cycles N`。它们不自动联动吸盘。

吸盘手动入口：

```bash
bash sim.sh suction status
bash sim.sh suction watch
bash sim.sh suction pump 4
bash sim.sh suction vent 4
bash sim.sh suction off 4
bash sim.sh suction stage status --json
```

pump/off/vent接受多个传感器ID或all。旧 `suction prepare`持续四泵；`gait 4/8/12/16`让指定脚持续排气、其他脚抽气；`gait finish`恢复四泵；提示不会自动关阀，也不驱动电机。独立分段 `stage prepare/release ID/attach ID或all/cancel`建立有身份的本次许可，不能与旧手动提示混为一层；手动接管会撤销分段许可。

R4 独立功能保留在以下入口。实机诊断需要独立承托，按既有流程在诊断前后回零并确认状态。已退役的 J1 ANGLE 和全机主机限幅 PD 不再启用。

| R4 功能 | 入口与范围 |
|---|---|
| 手动关节与报告 | `R4 hw release/lock` 会改变关节状态。`R4 hw report` 读取已保存的电机记录 |
| 原地抬腿 | `R4 hw diag prepare --all` 用于准备原地抬腿参考。`R4_2 hw diag FL RR` 是实机动作入口 |
| 后腿专项 | 保留 `python3 scripts/r4_rear_diagnostic.py` 命令。准备时用 `prepare --leg rear_left` 或 `prepare --leg rear_right`，不支持 `--all`。仅 `run` 提交动作，须指定同一条腿，速度可选 `--speed 0.5` 或 `--speed 1.0`，峰值保持可选 `--peak-hold 2` |

传感器独立维护保留 `suction/run.sh` 原入口（`doctor/probe/status/monitor/backup/relay-probe`等）；传感器模式/地址/继电器参数写入只用于明确维护，不是联合测试的必做步骤。先查 `bash suction/run.sh --help` 和实际配置，勿在后台占用串口时开第二个串口拥有者。

<a id="calibration"></a>
## 标定、参数版本与回退

本地R5基准配置SHA-256：

```text
7a15063bee3ea70ffc91d0f742779e759a4822ef332b24acbb373fa77f0354ca
```

2026-11-20曾用相差2π的J6零位临时恢复回零，历史配置和哈希保存在 `runtime/R5/calibration_history/J6_TURN_BRANCH_20261120/`。板端实际配置以迁移输出的SHA及后续参数修改回执为准。

<a id="motor-estop"></a>
### 电机软急停与板端复位

仅用于机身独立承托、关节失去驱动力后也不会造成危险的 R5 台架试验。**PAUSE 继续停止推进并保持输出**。G20 0.3.8 和新版网页顶部的红色按钮单击即发出软急停，不弹确认。板端收到后向当前电机进程发 STOP 并写入锁定文件。执行器在使能前和每次发送运动帧前检查锁定，联合任务在下一次检查时终止推进并尝试撤销气路许可。软急停不主动切换泵阀，已经发出的动作可能仍会完成。它没有切断电源，任一轴是否实际卸力须现场核实。

遥控依赖当前板端连接、有效控制密钥和可用的触屏应用。断网、弹窗、执行器阻塞或串口故障都可能妨碍停机，没有固定响应时间保证。未确认时应按现场规程隔离动力。应另配独立硬件急停并核验停机后机构下落和夹伤风险。此功能不适合依靠关节保持力支撑机身的工况。

**首次更新验证**　电机动力隔离、独立承托、吸盘脱附且没有活动任务时，先完成下方[构建和虚拟串口测试](#r5-j6-startup)第 1～8 步。若已有软急停锁定，先查明原因，保留锁定。不要为通过测试直接复位。核对能力字段 `motor_estop_revision=1`。以下命令逐条执行，任一异常先停止核对。

1. 运行联合控制和监控回归。软急停测试使用临时文件和模拟服务。

```bash
bash sim.sh combined test
```

```bash
bash sim.sh monitor test
```

2. 只重载已安装的监控进程，确认网页服务已运行。不要启动电机或吸盘服务。

```bash
systemctl try-restart im6014-monitor-control.service
```

```bash
systemctl restart im6014-monitor.service
```

```bash
systemctl is-active im6014-monitor.service
```

3. 核对起始状态。正常未锁时 `latched` 为 `false`，不可读取时为 `null`，此时禁止启动。确认电机服务已退出。

```bash
bash sim.sh R5 hw emergency-status
```

```bash
systemctl show im6014-r5-servo.service -p ActiveState -p MainPID
```

4. 在未使能状态使用已授权 G20 的「电机软急停」，核对网页和 G20 都显示已锁定，再用下方状态命令确认 `latched` 为 `true`。板端本地也可用下列第一条命令单独触发。重复触发不解锁。

```bash
bash sim.sh R5 hw emergency-stop
```

```bash
bash sim.sh R5 hw emergency-status
```

5. 排除危险、确认机身有独立承托后，板端 root 可显式复位。要求电机服务 inactive 或 failed 且 MainPID 为 0，共用控制锁和电机套接字锁可独占，距最近一次锁定至少 3 秒。命令只解除锁定，不使能、不回零、不恢复任务。再次检查 `latched` 为 `false` 和电机服务仍退出。需要分别验证网页、G20 和本地命令时，每次从未锁定状态开始。

```bash
bash sim.sh R5 hw emergency-reset --confirm-supported
```

```bash
bash sim.sh R5 hw emergency-status
```

```bash
systemctl show im6014-r5-servo.service -p ActiveState -p MainPID
```

此检查只覆盖请求、锁定和复位。实际停止距离、响应时间和各轴卸力需要独立验证。锁定文件 `/var/lib/im6014-r5-motor-stop` 在项目和标定目录之外，重启、重连、清除页面历史都不会复位。不要手工删除它。

<a id="g20-reset"></a>
### 配对 G20 解除软急停

G20 0.3.11（17）增加单台配对复位。原有板端 root 命令继续有效。网页可查看状态和发出急停，普通控制密钥不能单独复位。只在现场可观察整机、已独立承托且有独立断动力措施的台架上使用。监控仍沿用原 HTTP 网络，只在可信隔离局域网使用，避免将控制服务暴露到公网。

**部署**　先隔离电机动力、确保足端脱附、泵阀已全关、没有活动任务或其他控制进程。核实 R4/R5 电机服务均已退出。维护期间 G20 和网页无法急停。进入板端原主目录。

```bash
cd /root/control_r4
```

```bash
systemctl stop im6014-monitor.service im6014-monitor-control.socket im6014-monitor-control.service
```

备份并按原相对路径上传 `controllers/r5/emergency.py`，`monitoring/` 下的 `actions.py`、`server.py`、`worker.py`、新增的 `g20_reset.py`，以及 `monitoring/tests/` 下的 `test_http.py` 和 `test_emergency.py`。保留 runtime、build、日志、密钥、急停文件和标定。无需编译 R5。核对板端有 /usr/bin/openssl，运行监控回归。测试使用临时密钥、模拟服务和临时急停文件。

```bash
/usr/bin/openssl version
```

```bash
bash sim.sh monitor test
```

**首次配对**　同签名覆盖升级 G20，保留应用数据。在「控制 → 独立操作 → G20 复位授权」查看本机的 64 位 SHA-256 指纹。现场核对设备，在板端 root 终端执行下列命令，提示后输入本机完整指纹。登记无需急停或使能。

```bash
python3 -m monitoring.g20_reset pair
```

指纹保存在项目外的 `/var/lib/im6014-g20-reset.sha256`，只接受单台。更换遥控器、清除应用数据或丢失签名密钥时，现场停用监控并由管理员核实旧设备、将原指纹文件移至安全备份再重新配对。不要操作 `/var/lib/im6014-r5-motor-stop`。私钥保存在 AndroidKeyStore。若设备不支持或板端不能验证签名，保留板端终端复位流程。

```bash
systemctl start im6014-monitor-control.socket im6014-monitor.service
```

**隔离验收**　保持动力隔离。加载控制密钥，退出监测档和按键校准。按前节的隔离验证方法核对急停锁定。进入「控制 → 独立操作」，服务退出且联合任务空闲时，先测试提前松手、取消确认、切换页面，逐次核实仍锁定。再长按满 3 秒松开，逐项现场确认，点「确认仅解除锁定」。右上角仍为单击急停。请分别核对下列两条回执，应为 `latched=false`、电机服务 inactive 或 failed、MainPID=0。核实无电机启动、回零、任务恢复或气路写入。首次联调通过前保留板端维护通道。

```bash
bash sim.sh R5 hw emergency-status
```

```bash
systemctl show im6014-r5-servo.service -p ActiveState -p MainPID
```

板端将一次性凭据绑定本次锁定，核对持有时间、签名、任务、服务和独占锁。最后一张凭据自板端签发至清除锁定最多 2 秒。出现新急停或超时会拒绝旧确认。掉线无法撤回已经发出的请求，先核对状态，禁止盲目重发。软急停回执不能证明各轴卸力。重新使能必须重新核对现场、姿态和回零路径，单独操作。

<a id="r5-j6-startup"></a>
### 板端配置保护与断电回零

R5 启动保护 revision 3 覆盖全部 16 轴。保留原始标定文件和运动参数。常规角度检查关闭时，启动检查仍然生效。程序检查两个 STOP 采样，间隔约 10 ms。各轴速度绝对值不得超过 0.1 rad/s，两次位置差不得超过 0.5°。每轴只考虑标定零位和相邻 ±1 圈。两次反馈须在同一唯一候选范围内。每条腿的第 2 关节限 ±70°，其余关节限 ±90°。已确认的机械限位可进一步收窄该范围。任一轴无解、数据无效或不稳定，都不能进入软使能。

只有全轴通过后才更新本次会话的零位副本。绝对位置指令和反馈换算共用该副本。运行中不重新选圈，新鲜反馈相对上一有效样本发生 ≥π 跳变时触发现有严重保护，尝试全机 STOP。再次请求回零时也核验反馈和插值起点。此检查不能判断机械错装、零位滑移、机身承托或零件之间的实际间隙。

#### 2026-12-14 碰撞后的板端软件验证

先保持停用实机。将更新后的项目合并到 TQ3588，保留板端配置、日志和缓存。以下步骤仅用于电机及负载已安全隔离的维护窗口。逐条执行，任何一步异常都应停下核查。以下命令不启动电机服务。

1. 进入项目目录。

```bash
cd /root/control_r4
```

2. 确认服务为 inactive 或 failed，MainPID 为 0。另确认没有独立电机进程或进行中的任务。

```bash
systemctl show im6014-r5-servo.service -p ActiveState -p MainPID
```

3. 核对保护配置。12 月 14 日基准为 `7a15063bee3ea70ffc91d0f742779e759a4822ef332b24acbb373fa77f0354ca`。

```bash
sha256sum /var/lib/im6014-r5/hardware.conf
```

4. 配置构建并启用测试。

```bash
cmake -S embedded_sim/r5 -B build/R5 -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

5. 重新构建执行器、纯控制测试与假电机。

```bash
cmake --build build/R5 --target r5ctl r5_1_stage_control_test r5_stage_pty_motors -j 4
```

6. 确认下列两项均执行并通过。测试使用内存数据和虚拟串口，不打开实机端口。

```bash
ctest --test-dir build/R5 -R '^r5_1_stage_(control|pty)$' --no-tests=error --output-on-failure
```

7. 确认 `r5_startup_turn_guard_revision` 为 3，`r5_startup_guard_axes` 为 16，`motor_estop_revision` 为 1。此命令只核对磁盘上的二进制。

```bash
./build/R5/r5ctl capabilities
```

8. 确认配置校验通过。该操作不打开串口。

```bash
./build/R5/r5ctl validate --config /var/lib/im6014-r5/hardware.conf --gait R5_2-1
```

**软件验证到此为止。** 现场人员仍需排查碰撞损伤、线束、机械零位、独立承托和回零路径。通过软件测试不能作为恢复实机的依据。不要用重新标定、提高力矩预算或直接重启回零排查本次事故。

现场另行批准实机检查后，注意 `R5 hw check` 会发送 STOP，影响电机输出。已标定设备应看到 `R5_STARTUP_CHECK`。核对 J1 到 J16 的 `turn_offsets`、`stop_raw_rad`、`saved_zero_rad`、`effective_zero_rad`、`start_model_deg` 和独立测得的机械姿态。拒绝时查看 `R5_STARTUP_REJECTED` 和关节编号。实际启动会重新独立采样，成功打印 `R5_STARTUP`，结束后同名 `.csv.session.txt` 保留 `startup_encoder_turn`。旧版 J6 专用字段继续保留。

`protect-config` 用于保护已有标定。已使用 `/var/lib/im6014-r5/hardware.conf` 的设备无需重复迁移。历史临时减圈脚本只用于查档。

当前增益组为R5P002：支撑60/1.2；J2/J6/J10/J14摆动25/0.4，其余12轴20/0.4；全轴预测预算20 N·m。R4独立预算仍10，不随R5调参变化。调参及标定数据在 `runtime/R5/parameter_history/` 和 `runtime/R5/calibration_history/`，历史快照不可覆盖。

```text
q_model = direction × (q_motor_output − zero)
发送位置 = zero + direction × q_ref
新零位 = 旧零位 + direction × radians(已摆正并锁回的旧模型目标角)
```

编码层已处理减速比38/3，不再重复换算。模型零姿态不等于随意四脚放平；以模型约定的刚性结构姿态为准，不把软杯压缩形变记为零位。

两种标定方式：

- **全机STOP采零**：独立承托、实际脱附/OFF、停止后台，备份当前配置；手动把16轴摆成模型q=0并固定，执行 `R5 hw zero`。20次STOP采样，漂移>0.5°或速度>0.1rad/s拒绝写入；成功会写全部16轴zero_rad。自动 `.before_zero`可能被下一次覆盖，应另存唯一批次快照。
- **保持姿态捕获**：当前采用的方法。逐轴/组release→手摆→lock，最后一次锁回目标为准；完成上游调整后复核下游脚端。全部锁回、MANUAL_HOLD、反馈健康时，从驻留后台保存完整精度target_deg、q_deg、session、请求编号和原配置SHA/原文件。按上式计算；未调整且target0的轴保留原token，避免把PD保持误差当零位偏差。**先保存姿态，再停后台写入并重启加载**；停机后无需重新按松动姿态采样。保持期间不要home返回旧零位，现有zero入口不支持带保持直接采零，也不热加载新配置。

需要完整精度读数时，板端可只读查询（不发动作、不改零位）：

```bash
python3 - <<'PY'
import json
from controllers.r5.service import status
s = status()
keys = ('stage_session', 'state', 'fault_hold', 'joint_request_id',
        'manual_applied_request_id', 'channel_available', 'feedback_fresh_axes',
        'q_deg', 'target_deg', 'released_joints', 'relocking_joints')
print(json.dumps({k: s.get(k) for k in keys}, ensure_ascii=False, indent=2))
PY
```

将本次读数、真实before原件与SHA归档后，再按该批次数据生成受哈希校验的差异写入。不要套用历史一次性脚本里写死的旧会话、角度或哈希。

每次标定或Kp/Kd/预算修改：改前保存板端真实完整配置、SHA和参数组；改后只合并指定键/轴，保存after文件、SHA、原因和测试条件，再validate、明确重启读取。标定期间保持承托/脱附/OFF。不能用模板、聊天中舍入数或旧完整快照覆盖板端最新零位。

参数档位从R5P003继续追加；单独改标定另建批次，五组超参不变时不新建Kp版本。完整文件SHA包含标定/格式；参数组SHA只覆盖16轴的stance_kp、stance_kd、swing_kp、swing_kd、torque_budget_nm，具体规范见[标定历史与参数组格式](archive/PROJECT_HANDOFF_HISTORY.md#parameter-history)。

只回退Kp25→20时，保留预算20和最新零位；不直接复制P000整文件把预算退成10。任何回退也留存前后哈希和范围。参数文件在磁盘改变，不证明正在运行的后台已读取；需用对应会话日志核对实际增益/预算。

<a id="limits"></a>
## 控制与放行条件

```text
预测需求 = Kp(q_ref−q) + Kd(dq_ref−dq) + 轨迹前馈 + 学到的负载偏置
```

电机执行内部位置/速度PD；预算是主机预测需求保护线，不是硬限流、普通输出裁剪或持续额定力矩。调大预算不直接增加输出，也不保证物理余量。

| 项目 | 当前R5规则 |
|---|---|
| 执行 | 原100Hz样本顺序推进；只在已校验低速四腿计划支撑边界增加等待，不跳样/空中正常暂停 |
| 回零/起始参考 | 误差≤0.5°，回零连续0.3s；软使能约1s、回零约10s |
| 支撑/分段等待 | 计划全支撑、增益恢复、误差≤5°、速度≤2°/s，最低0.5s、连续稳定0.3s、首次到位超时10s |
| 支撑力矩余量 | 每轴预测/反馈需求均留≥15%预算；当前20预算即≥3 N·m |
| 补偿 | 死区0.1°、系数0.5/s、限幅min(6,0.6×预算)=6 N·m、变化率≤2 N·m/s |
| 学习/冻结 | 慢速稳定计划支撑才学习；摆动/动态/切换/大误差期间冻结学习，已有偏置保留；预算最后15%禁止继续增大需求 |
| 角度范围 | 全16轴目标/反馈上下限检查关闭；不代表机械行程无限 |
| 普通异常 | >30ms控制/通信间隔锁存FAULT_HOLD，不追赶补样；通信失败隔离整通道4轴，健康通道继续控制 |
| 严重保护 | 超该轴预算、有效驱动错误/警告/motor_timeout、模式/ID错误、驱动>70℃或绕组>80℃、电压<16或>85V、非有限值等尝试全机STOP并退出 |

编码器稳定和计划接触不证明实物触地、密封、无滑移或机身稳定。dq_ref参与D项，不是独立硬速度限制。无报文超时与有效报文内motor_timeout位属于不同故障类型。

吸盘现行策略在 [stage_control.json](suction/config/stage_control.json)：

| 条件 | 当前值 |
|---|---|
| 首次/重新吸附 | p≤−20kPa，至少2个不同新采样、跨度≥0.3s，超时3s |
| 达标后泵 | 持续ON，不是到−20就停泵保压 |
| 首次排气 | p≥−0.5kPa、允许正压；最低1.2s、至少2个新采样/0.3s，超时3s |
| 已确认后的压力数值保持门 | attach/release两项均关闭，软杯压力弹性变化不撤销已完成许可 |
| 仍检查 | 压力valid/fresh、有限且−101～+101kPa，数据/继电器年龄与采样间隔≤1.2s，泵阀输出及会话/seq/revision/policy身份 |

新动作/新任务不继承旧许可，数据/输出/身份异常仍会中止。初始压力±0.5kPa门已解除，起步仍需反馈健康、四泵四阀OFF及合法任务状态。命令失败可能发生在部分继电器已切换之后，未知结果先读状态，不自动重发。

<a id="maintenance"></a>
## 部署和维护

### 当前 V3 版本

使用 [V3 上传与控制验收清单](#free-v3)。旧版仅做缓存兼容的清单不包含本次原生控制和监控改动。

### 2026-12-17 原自由控制兼容性更新（历史）

沿用同一台 TQ3588 的 `/root/control_r4`。在独立承托、脱附、动力隔离、气路输出已处理、无活动任务且相关服务和套接字已停的维护窗口合并上传。保留现场备份。按原路径上传下列文件，不做镜像删除，不嵌套第二层 `control_r4`，传输时保持文件原字节和换行。

- 根目录的 `sim.sh`、`r5_sim.sh`、`README.md`、`PROJECT_HANDOFF.md`。
- `coordination/free_plan.py`、`coordination/free_cli.py`、`coordination/tests/test_free_control.py`。
- `embedded_sim/r5/free_planner/` 内源码、配置头文件、来源清单、构建描述和测试一起更新。

板端保留 `runtime/`、`build/`、`logs/`、`suction/` 以及项目外的标定和服务。以上清单已覆盖从 12 月 16 日统一版以来的本轮差异。上传完成后按[只读核验](#free-baseline)操作。下面的整目录交接记录只适用于此前清理旧工程的场景。

### 2026-12-16 同一台 TQ3588 整目录交接（历史）

本地为源码基准。沿用板端目录 `/root/control_r4`，把新工程准备在同级空目录，切换后保留原目录。不要把压缩包解压覆盖旧树，旧测试与已撤销入口会继续被发现。不要把 Windows 的 Git 目录传上板，也不要用删除式同步清理现场。

| 范围 | 本次交付及后续维护 |
|---|---|
| 程序、诊断、测试、模型和原始轨迹 | 与本地同路径同内容。保留兼容入口、来源档案和回退资料，不恢复 R1D、旧左后专项和已迁移脚本。 |
| 标定、参数和气路 | 板端优先使用 `/var/lib/im6014-r5/hardware.conf`。保护配置、软急停状态、网页密钥及 systemd 单元均在项目外，包不改写。准备时沿用板端项目内硬件配置、气路策略及现场记录，历史 J6/J10 文件不参与加载。 |
| 参考缓存 | 共 14 组。单足默认四步、普通 70° 与 PID 共用的一组、P003 独立一组、双足两周期 60°/25° 和 G2 各一组、自由选腿 `1w 2w 3w 4w 4s 1a 3a 1d 2w4s`。默认双足 35°/40° 两周期、4a、4d 不在这批有效缓存中。按所需档位先查，确实缺失时再在停服窗口显式准备。 |
| `build/` | 复用同板导出的 14 个 ARM64 程序、6 份 CTest 登记和自由规划构建回执。未带编译中间产物。CTest 登记含原绝对路径，切换前不要从预备目录执行。需要重建时先重新配置，按下表走对应入口。 |
| 日志与备份 | 原始板端导出包单独留存。准备时从原目录复制当前 `logs/` 与 `suction/log/` 的数据、事件、运行和备份文件，不用旧导出记录覆盖新记录。原工程中的 Git、编译中间产物、旧文件和尝试记录留在回退目录。 |

**仅在同机停服维护窗口操作。** 先独立承托、确认脱附、动力隔离、气路输出已处理、无活动任务及后台写入。另存当前工程和受保护配置的备份。把交付包上传至 `/root/`，保留原名。以下步骤不会自动停服、启动、回零或复位。核对服务及套接字状态，发现活动、过渡中或状态不明就暂停。另查手工启动的进程。

```bash
systemctl is-active im6014-r4-servo.service im6014-r5-servo.service im6014-suction.service im6014-monitor.service im6014-monitor-control.socket im6014-monitor-control.service
```

核对上传包的 SHA-256 与交付值相同。

```bash
sha256sum /root/control_r4_unified_20261216.zip
```

用板端 Python 运行包外层的准备工具。它只新建 `/root/control_r4.new`，核对包内文件、现场差异和新增缓存配对，保留可执行权限。仅当输出 `READY`、保护配置摘要与现场相符且现场保持不变时才继续。报错时保留原目录，查明原因，不切换或合并未完成的目录。

```bash
python3 -I -B /root/control_r4_unified_20261216.zip --prepare
```

**确认需要切换后**，退出工程目录，保持停服。以下两条改名命令必须分别看到本次改名成功的输出。目标已存在时 `-n` 会跳过，不能只看退出码。

```bash
cd /root
```

先保留原目录。

```bash
mv -Tnv /root/control_r4 /root/control_r4.before_20261216
```

再将已验证的新目录放回原路径。

```bash
mv -Tnv /root/control_r4.new /root/control_r4
```

**正常切换后的离线验收**　在新工程根目录按下文[软件测试](#checks)核对 capabilities、配置 validate、CTest 名单、联合和网页测试，再按对应任务核对 PID、P003、双足与自由选腿的 `--cache-only`。能力预期为启动保护版本 3、16 轴、软急停版本 1。任一不符先停查。软件核对通过只说明相应离线检查通过。

```bash
cd /root/control_r4
```

<details>
<summary>仅在切换或验收失败时回退</summary>

如第二步未完成且原路径空缺，直接执行下方恢复命令。若已经切换但检查失败，先退出工程目录，在停服且无写入时将新目录另存，保留切换后新增的数据。原路径仍被占用时不要覆盖。

```bash
mv -Tnv /root/control_r4 /root/control_r4.review_20261216
```

仅在确认原路径空缺且备份目录完好时恢复。

```bash
mv -Tnv /root/control_r4.before_20261216 /root/control_r4
```

</details>

### 日常增量维护

先备份，逐项保留现场配置、记录和有效缓存。仅同步源码不会重载已运行的进程。

| 改动 | 需要的维护 |
|---|---|
| 仅本文/交接说明 | 不构建、不生成缓存、不重启后台 |
| 本次诊断归类 | 配套同步 `controllers/r4/service.py`、`controllers/r5/service.py`、`diagnostics/`、后腿兼容入口及测试。单独移动诊断程序无需生成新轨迹。新版导出检查在重新配置 R5 测试构建后登记 |
| 电机C++或缺少二进制 | 承托、脱附/OFF、停止服务后，板端明确 `R5 hw build` |
| P003 或自由选腿参考有变化 | [P003 用自己的准备入口](#single-swing)，[自由参考按按键串准备](#free-combined)。两者不复用普通 70° 的缓存 |
| 只更新 G20 安装包 | 核对应用版本和菜单。若板端接口未变，无需仅为 APK 重建电机程序或参考 |
| R5_1规划/导出身份变化或四腿缓存缺失 | 停电机后台，按需 `R5_1 hw stage prepare --steps 4`，再cache-only检查 |
| 双足规划/导出身份变化或缓存缺失 | 停电机后台，按所用角度和周期执行 `R5 hw biped prepare`，再用相同档位cache-only检查 |
| 仅运行配置Kp/Kd/预算/零位 | 备份并仅合并指定值，validate，明确停启加载；不因这些R5运行配置重建相同轨迹 |
| 吸盘后台/硬件配置/policy变化 | 气路输出已明确处理、无联合任务，显式重启吸盘后台；只改JSON不等于已加载 |
| 首次安装或服务文件变化 | `R5 hw service-install`、`suction service-install`；安装不自动启动/开机使能 |

R5离线常用缓存入口是 `R5 hw prepare-gaits`；普通运行不自动编译或导出。`hw prepare`与`prepare-gaits`不是同一操作。R4对应维护为 `R4 hw build/deploy/prepare-gaits`，沿用R4独立配置，不照搬R5标定或预算。

<a id="checks"></a>
### 软件测试、现场诊断与维护工具

[历史交接的目录索引](archive/PROJECT_HANDOFF_HISTORY.md#inventory)列出测试目录、诊断分工和兼容入口。下表按问题选择检查范围，板端测试留到维护窗口。不要批量运行名称含 `test`、`trial`、`diagnostic` 的文件。

| 改动或问题 | 优先查看 | 范围和限制 |
|---|---|---|
| 电机分段、规划和参考 | `build/R5` 内的 CTest | `r5_1_*`、`r5_single_swing_*`、`r5_biped_*`、`r5_2_1_export_contract`。先核对当前构建注册的名称，避免沿用旧的测试编号 |
| 诊断输出与命令分发 | R4 构建下的 `*_hardware_joint_diagnostic`、`*_hardware_setup`、`*_hardware_support_report`，R4_1 另有 `r4_1_rear_diagnostic`、`r4_stationary_diagnostic` | 对应 `controllers/r4/tests/` 的模拟后台与临时文件检查，关节输出检查同时覆盖 R4、R5 |
| 通信时序、调度和日志 | `r5_cycle_timing`、`r5_scheduler_trial`、`r5_async_csv` | R5 复用 `controllers/r4/tests/` 的 C++ 文件。调度配置另有 `controllers/r5/tests/test_scheduler_trial_setup.py` |
| 自由首腿规划 | [自由规划验证](#free-planner) | 单独构建于 `build/R5_free`，普通 R5 的 CTest 不含这组测试 |
| 联合任务、互锁和停止 | `bash sim.sh combined test` | 发现 `coordination/tests/test_*.py`。带 `--native-pty` 时改走原生虚拟电机专项，要求电机服务停止并具备对应构建产物 |
| 网页请求、状态和回执 | `bash sim.sh monitor test` | 发现 `monitoring/tests/`，G20 应用的离线检查在独立工程内 |
| 吸盘状态机和协议 | `sh suction/run.sh test` | 发现 `suction/tests/`。另一个名为 `suction/src/suction_app/actuator_test.py` 的文件由设备命令调用，可驱动泵阀 |
| 日志分析与硬件诊断 | [设备入口](#interfaces)、[原始日志](#logs) | [离线报告](diagnostics/r4_support_report.py) 读已保存 CSV。关节 release/lock、后腿回放、静态抬腿以及设备检查涉及硬件，不能用来判定软件测试是否通过 |
| 试验参数与维护 | [J10 对照](#j10)、[调度对照](#scheduler) | `r5_j10_trial.py`、`r5_support_error.py` 有配置写入路径。`r5_scheduler_trial.py` 的状态查询与启用、停用是不同操作 |

以下是已有板端构建的专项检查。只选与本轮改动有关的项。先核对电机服务已经停止，避免高负载检查干扰实机控制。下列命令不包含服务启动、回零或动作放行。

查看现有可执行程序声明的能力。

```bash
./build/R5/r5ctl capabilities
```

列出当前构建的测试名称。

```bash
ctest --test-dir build/R5 -N
```

检查周期计时、调度与异步日志。

```bash
ctest --test-dir build/R5 -R '^r5_(cycle_timing|scheduler_trial|async_csv)$' --output-on-failure
```

检查调度试验的配置工具。

```bash
python3 -m unittest discover -s controllers/r5/tests -p test_scheduler_trial_setup.py
```

仅需查旧任务记录兼容性时，可单独运行此用例。完整的 `combined test` 已发现该文件。

```bash
PYTHONPATH=coordination/tests:. python3 -m unittest test_supervisor.CombinedSupervisor.test_journal_keeps_cycle_timing_and_accepts_legacy_status
```

<a id="scheduler"></a>
调度对照工具保留：`python3 scripts/r5_scheduler_trial.py status/enable/disable [--priority 10]`。默认关闭；enable/disable要求后台停止，仅写本服务的/run临时drop-in，不启动/停止服务、不改全系统调度。试验开启时仅回零/静止，禁止步态；它不是日常运行优化方案。

<a id="logs"></a>
## 日志与问题定位

| 数据 | 位置/用途 |
|---|---|
| 原生电机100Hz | `logs/hardware/R5_2-1/run_*.csv`，对应`.csv.session.txt`最终摘要 |
| 默认单足与普通 70° | `logs/combined/*.jsonl`，按 job 和档位区分 |
| 70° PID 采集 | `logs/combined_pid70/*.jsonl`，核对 `pid_variant` 及电机运行号 |
| P003 随腿推进 | `logs/combined_single_swing/*.jsonl`，独立参考与参数身份 |
| 双足三档 | `logs/combined_biped/*.jsonl`，核对周期、角度和 timing |
| 自由选腿 | `logs/combined_free/*.jsonl`，核对方向、首腿和摆腿序列 |
| 压力/继电器事件 | `suction/log/data/manual_*.csv`、`suction/log/records/manual_events.jsonl` |
| 手动关节记录 | R5 用 `logs/diagnostics/R5/joints/manual_*.json`，R4 用 `logs/diagnostics/joints/manual_*.json` |
| 参数/标定原件 | `runtime/R5/parameter_history/`、`runtime/R5/calibration_history/` |

问题发生后先保留该轮文件、session/PID、job、配置/轨迹SHA、时间和现场动作，避免先删日志或反复重跑。电机使用 `R5 hw status/logs`，吸盘使用 `suction status`、`suction stage status --json`，联合使用 `combined status --json`。必要时查 `journalctl -k` 对应时间段的USB/驱动事件。

原生每周期16行、任务分析窗口按source_index/phase划定，排除末尾残帧。联合/网页采样稀疏，最大角度和最大误差只是观测下限，不能直接与100Hz真峰值/RMS比较。参考峰值与实际峰值不在同一时刻，不可相减当同步误差；关节角不等于足端实际离地高度。

`control_sample`中的q/dq、参考、Kp/Kd、P/D、偏置、predicted来自同一条控制命令；原生CSV中的反馈在交换后，预测值使用交换前数据，存在约一个周期的错位。精确力矩分解优先使用匹配的control_sample。反馈力矩不等于外部手力。

`cycle_timing` revision1记录最多最先4次异常的前周期/故障周期；关注requests、serial_exchange、csv、console和sleep/wake区间，耗时含调度抢占，不能仅凭某段长就证明某硬件根因。`deadline_gap_count`与fault_count不是一回事。

`async_csv` revision1：1024周期有界队列，控制线程复制/入队，后台格式化/输出；写线程SCHED_OTHER/0。运行中finished/complete=false正常；正常STOP后应queued=0、accepted=streamed、rejected/skipped=0、error=none、flush_ok/complete=true。新csv_ms指入队耗时，写盘线程耗时看writer_max_ms。streamed或flush成功不保证突发失电的fsync耐久性。

<a id="web"></a>
## 网页监控

临时使用时，在板端独立终端执行 `bash sim.sh monitor`，电脑打开它输出的完整地址。也可打开普通地址进入只读页面，再在「连接与控制密钥」输入本次密钥。

电脑网页从 `catalog.profiles` 读取 4 个固定单足档和 3 个双足档。自由选腿由板端另列为 `free_combined`，可从 G20 的 B2 或终端 `combined-free` 发起。详见[任务对照](#tasks)。独立电机试验只提供默认单足四腿分段和默认双足两周期分段。网页也支持设备启动与回零、关节释放/锁回、四杯抽排气和状态日志。选定步态后先做实时预检。已有任务运行时，使用当前任务的放行或停止推进；手动设备操作需在其结束后进行。标定、参数写入、串口维护及独立R4诊断沿用维护入口。

「停止推进」保持电机和现有泵阀输出；「停电机服务并尝试卸力」位于维护停服区域。关闭网页或网络中断后，已接受的分段可以继续到本段边界，重连后查看任务和当前放行条件。开机网页与命令执行使用独立服务，重启网页仍可读现有任务，需要重新输入控制密钥。

本轮结束后，联合任务的「恢复与重新开始」显示故障记录对应的恢复状态。独立承托后按需要处理气路许可、四杯排气、确认实际脱附并停泵关阀。电机健康时回零到 WAIT。电机故障保持时先排故，再在脱附及八路 OFF 后执行停服和启动回零。每项操作单独确认；满足起始条件后实时预检并建立新任务。

**固定网址和开机自启。** 在路由器为板子保留当前内网IP，或确认板端已配置静态IP。下面以 `192.168.1.12` 为例，确认该地址后运行。确认先结束旧任务和临时监控进程，空出8765端口。

```bash
cd /root/control_r4
```

```bash
bash sim.sh monitor test
```

测试通过后安装网页服务。确认安装成功再配置开机启动。

```bash
bash sim.sh monitor service-install --host 192.168.1.12
```

```bash
systemctl enable --now im6014-monitor.service
```

打开 `http://192.168.1.12:8765/`。控制密钥在板端 `/var/lib/im6014-monitor/control.key`，用SSH查看并在网页输入。密钥保存在项目目录外，网页服务启动后只显示地址。开机启动网页和本机控制套接字；用页面按钮明确启动吸盘监测或让电机使能回零。网页局域网入口使用HTTP，使用可信的实验局域网；通过SSH进行隔离访问时可把安装地址改为 `127.0.0.1`。

仅能通过 SSH 访问时，板端可临时运行 `bash sim.sh monitor --host 127.0.0.1`。电脑运行 `ssh -N -L 8765:127.0.0.1:8765 root@板端IP`，浏览器访问 `http://127.0.0.1:8765/`。若改用 `--port 8766`，转发目标端口也改为 8766。

单采集器约2Hz显示、最多0.5Hz查询原生电机状态、1Hz吸盘缓存；日志尾有界读取，多个浏览器不增加串口查询；导出是低频监控数据，不能替代原生日志。

<a id="g20"></a>
### G20 遥操台

当前本地版本为 **0.3.11（17）**，参见[配对 G20 解除软急停](#g20-reset)。0.3.10 增加独立步态。下列记录描述旧版 B2 功能。

历史版本 **0.3.9（versionCode 15）**。电脑工程位于 `Teleoperation/G20Control`。B2 的档位选择与首腿和方向共同参与预检。更换选择需重新预检。见[G20 历次版本](archive/PROJECT_HANDOFF_HISTORY.md#g20-console)。

G20 通过局域网连接板端网页服务，已配置的局域网直连不依赖电脑或 USB。USB 桥接仍可选。先看网络连接，再看密钥授权和设备反馈。只读可查看菜单，执行前需要控制权限及对应的实时预检。诊断页分开显示当前告警、状态待确认和历史记录，收起提示不会清除电机故障或日志。

| 输入 | 用途 |
|---|---|
| B1 / B2 / SPAY | 固定动作链 / 自由选腿联合 / 监测 |
| L1 / L2 / R1 / R2 | 左前 / 左后 / 右前 / 右后。B2 下指定下一条指令的首腿 |
| 左摇杆 | B2 下上、下、左、右分别选择前进、后退、左转、右转。右摇杆保留，波轮未绑定 |
| H / 暂停 | 放行当前可用的人工段 / 停止推进并保持输出。已接受的动作按板端状态判断 |
| 三档开关 | B1 档、无活动任务或运动分段时，在独立操作中选择单腿并打开吸盘独立操作后，上抽气、中停泵关阀、下排气。B2 下不接管联合任务气路 |

物理控制默认停用。先在「按键校准」核对本机映射和仅验证模式。按键和触屏都受当前模式、任务归属及板端许可约束。

<a id="g20-free"></a>
### G20 自由选腿联合任务

在联合任务里选择「单足 · 自由选腿联合」并使用 B2 档。触屏选好首腿和方向后，实时预检通过才开放开始。左摇杆单次拨动可触发预检并打开开始确认。前进、后退各执行一整轮，转向沿用目标 90° 的九个子轮。首腿只决定本条指令的起点，活动任务不排队接收新选择。

| 方向 | 允许的首腿 | 单条指令的参考键 |
|---|---|---|
| 前进 | 左前、右前、左后、右后 | `1w`、`2w`、`3w`、`4w` |
| 后退 | 右后 | `4s` |
| 左转 | 左前、左后、右后 | `1a`、`3a`、`4a` |
| 右转 | 左前、右后 | `1d`、`4d` |

上述组合来自板端允许列表。每个组合还须有同身份的参考并通过实时预检。手柄的肩键排列和键串编号顺序不同，键串 1、2、3、4 依次为左前、右前、左后、右后。

首次接入自由联合或需要重新生成参考时，先同步新版源码。在机身独立承托、足端脱附、八路 OFF 的维护窗口检查电机服务。服务还在运行时，先用这条命令停服。

```bash
bash sim.sh R5 hw service-stop
```

停服后为可用的方向和首腿组合准备独立参考。可用组合沿用原规划的方向许可。

```bash
bash sim.sh combined-free prepare-g20
```

参考准备后，重新加载监控执行与网页进程。

```bash
systemctl try-restart im6014-monitor-control.service
```

```bash
systemctl restart im6014-monitor.service
```

首次使用左摇杆时，在 G20 的「按键校准」记录居中、上、下、左、右并保存。启用物理键时先勾选「仅验证按键」，核对 B2、首腿和摇杆方向。

实机准备先启动吸盘监测。

```bash
bash sim.sh suction service-start
```

确认四杯有有效压力数据，四泵四阀 OFF。

```bash
bash sim.sh suction status
```

启动电机并自动回零，等电机进入 WAIT。

```bash
bash sim.sh R5 hw service-start
```

```bash
bash sim.sh R5 hw status
```

在 G20 载入控制密钥，退出按键验证，再进行实时预检和开始确认。每轮的准备姿态、建压、排气、摆腿和重抽按联合任务提示用 H 或触屏逐段放行。

<a id="documents"></a>
## 文档与原始资料

<a id="field-records"></a>
### 现场记录的交接与核对

- 11 月 20 日的 1 份双足联合日志、4 份压力 CSV 和 1 份泵阀事件记录已按原路径压缩在 `archive/field/20261120.zip`。压缩包 SHA-256 为 `e82567b4f9e13a22e413b5a19f03c5c0b3738a1161b94183bdd54335f13734ce`。需要分析时解压到独立目录，避免与当前日志混用。
- 按 `runtime/board_import_history/BOARD_20261123/receipt.json` 核对全部 28 份原件。6 份日志按包内原路径查找，3 份 `attempt_*` 报告在原路径前加 `archive/`，其余 19 份仍在原位置。
- 现场压缩包沿用原日志的 Git 忽略规则。复制整目录会包含该包，仅通过 Git 交接时按现场授权另交档案。新日志由各记录程序按需创建。

### 历史整理记录

2026-11-21已为170个项目自有程序、脚本、页面和构建文件补充中文用途头注释；保留shebang、文档类型及各语言合法注释语法。仅新增说明文字，并同步R4当前源码哈希登记，控制参数、硬件配置、模型及原始参考未改；上游原件、第三方库、冻结来源和历史快照保持原字节。源码注释也会改变规划器/适配器身份，后续上传并使用这些源码时需在板端显式重新编译、重新准备对应轨迹缓存，不能把旧缓存身份当新源码验证结果。当次未运行项目、构建、测试或仿真。

2026-11-23基准已确认：后续开发以本地源码及交接记录为准，板端现有项目当次保持不动。已从板端下载快照补入28份本地缺失的实际吸盘配置、标定原件、原单足/双足参考和日志，未覆盖本地已有源码、硬件配置或验证状态记录；来源、逐文件SHA及范围见`runtime/board_import_history/BOARD_20261123/receipt.json`。旧参考清单保留原源码身份，仅补齐历史资料，不代表已适配当前加注释源码；未来部署本地版本仍须显式重新编译并prepare对应缓存。构建目录、Python缓存及33份旧说明未带回。

2026-11-19 将43份项目说明整合并移出，只保留根README和PROJECT_HANDOFF作为维护入口。上游原文、R4模型/原交付profile的哈希清单附件、第三方许可证和原始日志记录保留原字节；删除它们会破坏来源校验或丢失证据，不作为独立操作手册维护。

原文和旧两份主文档已存到项目外：`documentation_cleanup_20261119/original_documents.zip`，带逐文件SHA清单和整理验证记录。`archive/BACKUP_MANIFEST.json`、来源JSON及旧试验记录里的旧说明路径属于历史快照，不是当前导航；不篡改这些历史证据。合并上传不会自动删除板端旧说明，本次不操作板端文件。

后续操作方法只更新README，当前状态/决策/未完成项只更新PROJECT_HANDOFF；数值配置、日志和不可变快照仍放各自数据文件，不再逐次新增日期说明或复制多份README。
